"""
Pitlane Meshmerize — Live Bluetooth / USB Maze Mapper & Sensor Visualizer
Zero external dependencies (Python standard library + tkinter + Win32 COM API).

Parses:
  - Live telemetry ('t'): @state,mask,err,cmdL,cmdR,cm[,replayStep]
  - ALT route ('v' or streamed at finish): Plan <turn+cm>...G<goal cm>#<CRC16>
  - EEPROM & live run logs ('l' or live serial): Run:, J cm=.. exits=.. move=..,
    P ms=.. or P turn=.. ms=.., G cm=.., LineSearch dir=.. err=.. cm=.., Resync .., Stop ..
  - Sensor test ('p'): Line L->R ........ error ...
  - Status ('?'): TRIAL/MAIN, reset warning, Last recorded fault
"""

import binascii
import ctypes
from ctypes import wintypes
import heapq
import math
import cmath
import os
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk
import winreg


# ---------------------------------------------------------------------------
# Win32 COM Port Wrapper (no pyserial required; works with USB & Bluetooth SPP)
# ---------------------------------------------------------------------------
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
kernel32.CreateFileW.restype = wintypes.HANDLE
kernel32.CreateFileW.argtypes = [
    wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
    wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
]
kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
kernel32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
kernel32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
kernel32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
kernel32.ReadFile.argtypes = [
    wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
]
kernel32.WriteFile.argtypes = [
    wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
]
kernel32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]


def _bt_device_names():
    names = {}
    try:
        with winreg.OpenKey(
            winreg.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Services\BTHPORT\Parameters\Devices"
        ) as k:
            i = 0
            while True:
                try:
                    mac = winreg.EnumKey(k, i)
                    i += 1
                    with winreg.OpenKey(k, mac) as sk:
                        try:
                            raw, _ = winreg.QueryValueEx(sk, "Name")
                            nm = raw.rstrip(b"\x00").decode("utf-8", "replace") if isinstance(raw, bytes) else str(raw)
                            names[mac.upper()] = nm
                        except OSError:
                            pass
                except OSError:
                    break
    except OSError:
        pass
    return names


def _bt_com_map():
    # Map COMx -> paired Bluetooth device name by matching MAC inside Enum\BTHENUM
    bt_names = _bt_device_names()
    com_map = {}
    try:
        with winreg.OpenKey(
            winreg.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Enum\BTHENUM"
        ) as bth:
            si = 0
            while True:
                try:
                    svc = winreg.EnumKey(bth, si)
                    si += 1
                    with winreg.OpenKey(bth, svc) as sk:
                        di = 0
                        while True:
                            try:
                                inst = winreg.EnumKey(sk, di)
                                di += 1
                                with winreg.OpenKey(sk, inst) as ik:
                                    try:
                                        with winreg.OpenKey(ik, "Device Parameters") as dp:
                                            port_name, _ = winreg.QueryValueEx(dp, "PortName")
                                            m = re.search(r"&([0-9A-Fa-f]{12})_", inst)
                                            if m:
                                                mac = m.group(1).upper()
                                                if mac == "000000000000":
                                                    com_map[port_name] = "BT Incoming"
                                                else:
                                                    com_map[port_name] = bt_names.get(mac, f"BT {mac}")
                                    except OSError:
                                        pass
                            except OSError:
                                break
                except OSError:
                    break
    except OSError:
        pass
    return com_map


def _ble_uart_devices():
    # Discover paired BLE devices exposing the 0xFFE0 UART service (e.g. HM-10 / JDY-31 / BLE "HC-05")
    bt_names = _bt_device_names()
    found = {}
    try:
        with winreg.OpenKey(
            winreg.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Enum\BTHLEDEVICE"
        ) as root_k:
            si = 0
            while True:
                try:
                    svc = winreg.EnumKey(root_k, si)
                    si += 1
                    m = re.match(r"\{0000ffe0-.*?\}_([0-9A-Fa-f]{12})$", svc, re.I)
                    if not m:
                        continue
                    mac = m.group(1).upper()
                    name = bt_names.get(mac, f"BLE-{mac[-4:]}")
                    found[mac] = name
                except OSError:
                    break
    except OSError:
        pass
    return found


def list_serial_ports():
    bt_map = _bt_com_map()
    ble_map = _ble_uart_devices()
    ports = []
    for mac, name in ble_map.items():
        prio = 0 if "HC-" in name.upper() else 1
        ports.append((prio, 0, f"BLE:{mac}", f"BLE: {name} ({mac})"))
    try:
        with winreg.OpenKey(
            winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM"
        ) as key:
            i = 0
            while True:
                try:
                    dev_name, com_port, _ = winreg.EnumValue(key, i)
                    if com_port in bt_map:
                        label = f"{com_port} (BT: {bt_map[com_port]})"
                        prio = 0 if "HC-" in bt_map[com_port].upper() else 3
                    elif "Bth" in dev_name or "Bluetooth" in dev_name:
                        label = f"{com_port} (BT: {dev_name.split(chr(92))[-1]})"
                        prio = 3
                    else:
                        label = f"{com_port} (USB: {dev_name.split(chr(92))[-1]})"
                        prio = 1
                    ports.append((prio, int(re.sub(r"\D", "", com_port) or 999), com_port, label))
                    i += 1
                except OSError:
                    break
    except OSError:
        pass
    ports.sort(key=lambda item: (item[0], item[1], item[2]))
    return [(item[2], item[3]) for item in ports]


# ---------------------------------------------------------------------------
# Win32 BLE GATT UART Wrapper (OS BluetoothApis.dll + SetupAPI.dll, 0xFFE0)
# No PowerShell WinRT events or external compiled DLLs required.
# ---------------------------------------------------------------------------
FILE_SHARE_READ = 0x00000001
FILE_SHARE_WRITE = 0x00000002
DIGCF_PRESENT = 0x00000002
DIGCF_DEVICEINTERFACE = 0x00000010


class _GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", wintypes.DWORD),
        ("Data2", wintypes.WORD),
        ("Data3", wintypes.WORD),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class _SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
    _fields_ = [
        ("cbSize", wintypes.DWORD),
        ("InterfaceClassGuid", _GUID),
        ("Flags", wintypes.DWORD),
        ("Reserved", ctypes.c_void_p),
    ]


class _BTH_LE_UUID(ctypes.Structure):
    class _U(ctypes.Union):
        _fields_ = [("ShortUuid", wintypes.USHORT), ("LongUuid", _GUID)]

    _fields_ = [("IsShortUuid", wintypes.BOOLEAN), ("Value", _U)]


class _BTH_LE_GATT_SERVICE(ctypes.Structure):
    _fields_ = [("ServiceUuid", _BTH_LE_UUID), ("AttributeHandle", wintypes.USHORT)]


class _BTH_LE_GATT_CHARACTERISTIC(ctypes.Structure):
    _fields_ = [
        ("ServiceHandle", wintypes.USHORT),
        ("CharacteristicUuid", _BTH_LE_UUID),
        ("AttributeHandle", wintypes.USHORT),
        ("CharacteristicValueHandle", wintypes.USHORT),
        ("IsBroadcastable", wintypes.BOOLEAN),
        ("IsReadable", wintypes.BOOLEAN),
        ("IsWritable", wintypes.BOOLEAN),
        ("IsWritableWithoutResponse", wintypes.BOOLEAN),
        ("IsSignedWritable", wintypes.BOOLEAN),
        ("IsNotifiable", wintypes.BOOLEAN),
        ("IsIndicatable", wintypes.BOOLEAN),
        ("HasExtendedProperties", wintypes.BOOLEAN),
    ]


class _BTH_LE_GATT_DESCRIPTOR(ctypes.Structure):
    _fields_ = [
        ("ServiceHandle", wintypes.USHORT),
        ("CharacteristicHandle", wintypes.USHORT),
        ("DescriptorType", ctypes.c_int),
        ("DescriptorUuid", _BTH_LE_UUID),
        ("AttributeHandle", wintypes.USHORT),
    ]


class _BTH_LE_CEP(ctypes.Structure):
    _fields_ = [("IsReliableWriteEnabled", wintypes.BOOLEAN), ("IsAuxiliariesWritable", wintypes.BOOLEAN)]


class _BTH_LE_CCC(ctypes.Structure):
    _fields_ = [("IsSubscribeToNotification", wintypes.BOOLEAN), ("IsSubscribeToIndication", wintypes.BOOLEAN)]


class _BTH_LE_SCC(ctypes.Structure):
    _fields_ = [("IsBroadcast", wintypes.BOOLEAN)]


class _BTH_LE_CF(ctypes.Structure):
    _fields_ = [
        ("Format", wintypes.BYTE),
        ("Exponent", wintypes.BYTE),
        ("Unit", _BTH_LE_UUID),
        ("NameSpace", wintypes.BYTE),
        ("Description", _BTH_LE_UUID),
    ]


class _BTH_LE_DV_UNION(ctypes.Union):
    _fields_ = [
        ("CharacteristicExtendedProperties", _BTH_LE_CEP),
        ("ClientCharacteristicConfiguration", _BTH_LE_CCC),
        ("ServerCharacteristicConfiguration", _BTH_LE_SCC),
        ("CharacteristicFormat", _BTH_LE_CF),
    ]


class _BTH_LE_GATT_DESCRIPTOR_VALUE(ctypes.Structure):
    _fields_ = [
        ("DescriptorType", ctypes.c_int),
        ("DescriptorUuid", _BTH_LE_UUID),
        ("Value", _BTH_LE_DV_UNION),
        ("DataSize", wintypes.ULONG),
        ("Data", wintypes.BYTE * 1),
    ]


class _BTH_LE_GATT_CHARACTERISTIC_VALUE(ctypes.Structure):
    _fields_ = [("DataSize", wintypes.ULONG), ("Data", wintypes.BYTE * 1)]


class _BLUETOOTH_GATT_VALUE_CHANGED_EVENT_REGISTRATION(ctypes.Structure):
    _fields_ = [("NumCharacteristics", wintypes.USHORT), ("Characteristics", _BTH_LE_GATT_CHARACTERISTIC * 1)]


class _BLUETOOTH_GATT_VALUE_CHANGED_EVENT(ctypes.Structure):
    _fields_ = [
        ("ChangedAttributeHandle", wintypes.USHORT),
        ("CharacteristicValueDataSize", ctypes.c_size_t),
        ("CharacteristicValue", ctypes.POINTER(_BTH_LE_GATT_CHARACTERISTIC_VALUE)),
    ]


_GATT_EVENT_CALLBACK = ctypes.WINFUNCTYPE(None, ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)
_GUID_BT_GATT_SVC = _GUID(
    0x6E3BB679, 0x4372, 0x40C8, (ctypes.c_ubyte * 8)(0x9E, 0xAA, 0x45, 0x09, 0xDF, 0x26, 0x0C, 0xD8)
)


def _init_win32_gatt():
    setupapi = ctypes.WinDLL("setupapi.dll", use_last_error=True)
    bt = ctypes.WinDLL("BluetoothApis.dll", use_last_error=True)

    setupapi.SetupDiGetClassDevsW.restype = ctypes.c_void_p
    setupapi.SetupDiGetClassDevsW.argtypes = [
        ctypes.POINTER(_GUID), wintypes.LPCWSTR, wintypes.HWND, wintypes.DWORD
    ]
    setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
        ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(_GUID),
        wintypes.DWORD, ctypes.POINTER(_SP_DEVICE_INTERFACE_DATA),
    ]
    setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(_SP_DEVICE_INTERFACE_DATA),
        ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
    ]
    setupapi.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]

    bt.BluetoothGATTGetServices.restype = ctypes.c_long
    bt.BluetoothGATTGetServices.argtypes = [
        ctypes.c_void_p, wintypes.USHORT, ctypes.POINTER(_BTH_LE_GATT_SERVICE),
        ctypes.POINTER(wintypes.USHORT), wintypes.ULONG,
    ]
    bt.BluetoothGATTGetCharacteristics.restype = ctypes.c_long
    bt.BluetoothGATTGetCharacteristics.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(_BTH_LE_GATT_SERVICE), wintypes.USHORT,
        ctypes.POINTER(_BTH_LE_GATT_CHARACTERISTIC), ctypes.POINTER(wintypes.USHORT), wintypes.ULONG,
    ]
    bt.BluetoothGATTGetDescriptors.restype = ctypes.c_long
    bt.BluetoothGATTGetDescriptors.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(_BTH_LE_GATT_CHARACTERISTIC), wintypes.USHORT,
        ctypes.POINTER(_BTH_LE_GATT_DESCRIPTOR), ctypes.POINTER(wintypes.USHORT), wintypes.ULONG,
    ]
    bt.BluetoothGATTSetDescriptorValue.restype = ctypes.c_long
    bt.BluetoothGATTSetDescriptorValue.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(_BTH_LE_GATT_DESCRIPTOR),
        ctypes.POINTER(_BTH_LE_GATT_DESCRIPTOR_VALUE), wintypes.ULONG,
    ]
    bt.BluetoothGATTSetCharacteristicValue.restype = ctypes.c_long
    bt.BluetoothGATTSetCharacteristicValue.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(_BTH_LE_GATT_CHARACTERISTIC),
        ctypes.c_void_p, ctypes.c_uint64, wintypes.ULONG,
    ]
    bt.BluetoothGATTRegisterEvent.restype = ctypes.c_long
    bt.BluetoothGATTRegisterEvent.argtypes = [
        ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, _GATT_EVENT_CALLBACK,
        ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p), wintypes.ULONG,
    ]
    bt.BluetoothGATTUnregisterEvent.restype = ctypes.c_long
    bt.BluetoothGATTUnregisterEvent.argtypes = [ctypes.c_void_p, wintypes.ULONG]
    return setupapi, bt


def _gatt_short_uuid(u: _BTH_LE_UUID) -> int:
    if u.IsShortUuid:
        return int(u.Value.ShortUuid)
    return int(u.Value.LongUuid.Data1 & 0xFFFF)


def _find_ble_service_path(setupapi, mac_hex: str, svc_prefix: str = "0000ffe0-") -> str:
    hdev = setupapi.SetupDiGetClassDevsW(
        ctypes.byref(_GUID_BT_GATT_SVC), None, None, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE
    )
    if not hdev or hdev == INVALID_HANDLE_VALUE:
        return ""
    target = f"_{mac_hex.lower()}#"
    fallback = ""
    try:
        idx = 0
        detail_cb = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
        while True:
            did = _SP_DEVICE_INTERFACE_DATA()
            did.cbSize = ctypes.sizeof(_SP_DEVICE_INTERFACE_DATA)
            if not setupapi.SetupDiEnumDeviceInterfaces(
                hdev, None, ctypes.byref(_GUID_BT_GATT_SVC), idx, ctypes.byref(did)
            ):
                break
            idx += 1
            req = wintypes.DWORD(0)
            setupapi.SetupDiGetDeviceInterfaceDetailW(
                hdev, ctypes.byref(did), None, 0, ctypes.byref(req), None
            )
            if req.value < 8:
                continue
            buf = ctypes.create_string_buffer(req.value)
            ctypes.cast(buf, ctypes.POINTER(wintypes.DWORD))[0] = detail_cb
            if setupapi.SetupDiGetDeviceInterfaceDetailW(
                hdev, ctypes.byref(did), buf, req.value, ctypes.byref(req), None
            ):
                path = ctypes.wstring_at(ctypes.addressof(buf) + 4)
                low = path.lower()
                if target in low:
                    if svc_prefix in low:
                        return path
                    if not fallback:
                        fallback = path
    finally:
        setupapi.SetupDiDestroyDeviceInfoList(hdev)
    return fallback


class BleSerial:
    """Bridges a BLE 0xFFE0 UART device directly via Windows BluetoothApis.dll."""

    def __init__(self):
        self._handle = None
        self._evt_handle = None
        self._cb_ref = None
        self._reg_ref = None
        self._rx_char = None
        self._tx_char = None
        self._tx_chars = {}
        self._tx_uuid = 0
        self._cccd_desc = None
        self._rx_queue = queue.Queue()
        self._stop = threading.Event()
        self._io_lock = threading.Lock()
        self._sub_thread = None
        self._bt = None
        self._closed = True

    @property
    def is_open(self):
        return (not self._closed) and (self._handle is not None)

    def open(self, port_token: str, baud: int = 115200, dtr: bool = True):
        self.close()
        mac = port_token.split(":", 1)[1].strip()
        setupapi, bt = _init_win32_gatt()
        path = _find_ble_service_path(setupapi, mac, "0000ffe0-")
        if not path:
            raise OSError(f"BLE 0xFFE0 GATT interface not found for {mac}. Re-pair HC-05 in Windows Bluetooth settings.")

        h = kernel32.CreateFileW(
            path,
            GENERIC_READ | GENERIC_WRITE,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            None,
            OPEN_EXISTING,
            0,
            None,
        )
        if not h or h == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            raise OSError(err, f"Cannot open BLE GATT handle (WinError {err})")

        try:
            svc_cnt = wintypes.USHORT(0)
            bt.BluetoothGATTGetServices(h, 0, None, ctypes.byref(svc_cnt), 0)
            if svc_cnt.value == 0:
                raise OSError("BLE device exposes no GATT services on 0xFFE0 handle.")
            svcs = (_BTH_LE_GATT_SERVICE * svc_cnt.value)()
            svc_act = wintypes.USHORT(0)
            hr = bt.BluetoothGATTGetServices(h, svc_cnt.value, svcs, ctypes.byref(svc_act), 0)
            if hr != 0 or svc_act.value == 0:
                raise OSError(f"BluetoothGATTGetServices failed (0x{hr & 0xFFFFFFFF:08X})")

            target_svc = svcs[0]
            for i in range(svc_act.value):
                if _gatt_short_uuid(svcs[i].ServiceUuid) == 0xFFE0:
                    target_svc = svcs[i]
                    break

            char_cnt = wintypes.USHORT(0)
            bt.BluetoothGATTGetCharacteristics(h, ctypes.byref(target_svc), 0, None, ctypes.byref(char_cnt), 0)
            if char_cnt.value == 0:
                raise OSError("0xFFE0 GATT service has no characteristics.")
            chars = (_BTH_LE_GATT_CHARACTERISTIC * char_cnt.value)()
            char_act = wintypes.USHORT(0)
            hr = bt.BluetoothGATTGetCharacteristics(
                h, ctypes.byref(target_svc), char_cnt.value, chars, ctypes.byref(char_act), 0
            )
            if hr != 0 or char_act.value == 0:
                raise OSError(f"BluetoothGATTGetCharacteristics failed (0x{hr & 0xFFFFFFFF:08X})")

            rx_char = None
            tx_chars = {}
            for i in range(char_act.value):
                c = chars[i]
                su = _gatt_short_uuid(c.CharacteristicUuid)
                if c.IsNotifiable and (rx_char is None or su == 0xFFE1):
                    rx_char = c
                if c.IsWritable or c.IsWritableWithoutResponse:
                    tx_chars[su] = c

            tx_char = tx_chars.get(0xFFE1) or tx_chars.get(0xFFE2) or (next(iter(tx_chars.values()), None))

            if rx_char is None:
                raise OSError("BLE 0xFFE0 service has no Notifiable RX characteristic.")

            cccd_desc = None
            desc_cnt = wintypes.USHORT(0)
            bt.BluetoothGATTGetDescriptors(h, ctypes.byref(rx_char), 0, None, ctypes.byref(desc_cnt), 0)
            if desc_cnt.value > 0:
                descs = (_BTH_LE_GATT_DESCRIPTOR * desc_cnt.value)()
                desc_act = wintypes.USHORT(0)
                if bt.BluetoothGATTGetDescriptors(
                    h, ctypes.byref(rx_char), desc_cnt.value, descs, ctypes.byref(desc_act), 0
                ) == 0:
                    for i in range(desc_act.value):
                        if descs[i].DescriptorType == 2 or _gatt_short_uuid(descs[i].DescriptorUuid) == 0x2902:
                            cccd_desc = descs[i]
                            break

            self._bt = bt
            self._handle = h
            self._rx_char = rx_char
            self._tx_char = tx_char
            self._tx_chars = tx_chars
            self._tx_uuid = _gatt_short_uuid(tx_char.CharacteristicUuid) if tx_char else 0
            self._cccd_desc = cccd_desc
            self._rx_queue = queue.Queue()
            self._stop.clear()
            self._closed = False

            def _on_gatt_notify(_evt_type, evt_ptr, _ctx):
                if self._closed or not evt_ptr:
                    return
                ev = ctypes.cast(evt_ptr, ctypes.POINTER(_BLUETOOTH_GATT_VALUE_CHANGED_EVENT)).contents
                if not ev.CharacteristicValue:
                    return
                val_addr = ctypes.cast(ev.CharacteristicValue, ctypes.c_void_p).value
                if not val_addr:
                    return
                data_len = ctypes.c_ulong.from_address(val_addr).value
                if 0 < data_len <= 512:
                    raw = ctypes.string_at(val_addr + 4, data_len)
                    self._rx_queue.put(raw)

            self._cb_ref = _GATT_EVENT_CALLBACK(_on_gatt_notify)
            reg = _BLUETOOTH_GATT_VALUE_CHANGED_EVENT_REGISTRATION()
            reg.NumCharacteristics = 1
            reg.Characteristics[0] = rx_char
            self._reg_ref = reg
            evt_h = ctypes.c_void_p(0)
            hr = bt.BluetoothGATTRegisterEvent(
                h, 0, ctypes.byref(reg), self._cb_ref, None, ctypes.byref(evt_h), 0
            )
            if hr != 0:
                raise OSError(f"BluetoothGATTRegisterEvent failed (0x{hr & 0xFFFFFFFF:08X})")
            self._evt_handle = evt_h
        except Exception:
            self._closed = True
            self._handle = None
            kernel32.CloseHandle(h)
            raise

        self._sub_thread = threading.Thread(target=self._subscribe_worker, daemon=True)
        self._sub_thread.start()

    def _subscribe_worker(self):
        rx_u = _gatt_short_uuid(self._rx_char.CharacteristicUuid)
        tx_u = _gatt_short_uuid(self._tx_char.CharacteristicUuid) if self._tx_char else 0
        self._rx_queue.put(
            f"[PC] BLE GATT handle ready (RX=0x{rx_u:04X}, TX=0x{tx_u:04X}); enabling notifications...\n".encode("ascii")
        )
        warned = False
        while not self._stop.is_set() and not self._closed:
            if not self._cccd_desc:
                self._rx_queue.put(b"[PC] BLE GATT ready (no CCCD descriptor)\n")
                return
            dv = _BTH_LE_GATT_DESCRIPTOR_VALUE()
            dv.DescriptorType = 2
            dv.DescriptorUuid = self._cccd_desc.DescriptorUuid
            dv.Value.ClientCharacteristicConfiguration.IsSubscribeToNotification = 1
            dv.Value.ClientCharacteristicConfiguration.IsSubscribeToIndication = 0
            with self._io_lock:
                if self._closed or not self._handle:
                    return
                hr = self._bt.BluetoothGATTSetDescriptorValue(
                    self._handle, ctypes.byref(self._cccd_desc), ctypes.byref(dv), 0
                )
            if hr == 0:
                rx_u = _gatt_short_uuid(self._rx_char.CharacteristicUuid)
                tx_u = _gatt_short_uuid(self._tx_char.CharacteristicUuid) if self._tx_char else 0
                self._rx_queue.put(
                    f"[PC] BLE GATT connected & RX notifications active (RX=0x{rx_u:04X}, TX=0x{tx_u:04X})\n".encode("ascii")
                )
                return
            if not warned:
                self._rx_queue.put(
                    f"[PC] Waiting for HC-05 BLE link (0x{hr & 0xFFFFFFFF:08X} - power on robot & keep close)...\n".encode("ascii")
                )
                warned = True
            self._stop.wait(0.6)

    @property
    def tx_uuid(self) -> int:
        return self._tx_uuid

    def cycle_tx_char(self) -> int:
        if len(self._tx_chars) < 2:
            return self._tx_uuid
        uuids = sorted(self._tx_chars.keys())
        idx = (uuids.index(self._tx_uuid) + 1) % len(uuids) if self._tx_uuid in uuids else 0
        self._tx_uuid = uuids[idx]
        self._tx_char = self._tx_chars[self._tx_uuid]
        return self._tx_uuid

    def read_chunk(self, size: int = 512) -> bytes:
        if self._closed:
            return b""
        try:
            return self._rx_queue.get(timeout=0.1)
        except queue.Empty:
            return b""

    def write(self, data: bytes):
        if self._closed or not self._handle or not self._tx_char:
            return
        if not data:
            return
        flags = 0x20 if (self._tx_char.IsWritableWithoutResponse and not self._tx_char.IsWritable) else 0
        with self._io_lock:
            if self._closed or not self._handle:
                return
            for off in range(0, len(data), 20):
                chunk = data[off : off + 20]
                buf = ctypes.create_string_buffer(4 + len(chunk))
                ctypes.cast(buf, ctypes.POINTER(wintypes.ULONG))[0] = len(chunk)
                ctypes.memmove(ctypes.addressof(buf) + 4, chunk, len(chunk))
                hr = self._bt.BluetoothGATTSetCharacteristicValue(
                    self._handle,
                    ctypes.byref(self._tx_char),
                    ctypes.cast(buf, ctypes.c_void_p),
                    0,
                    flags,
                )
                if hr != 0:
                    raise OSError(f"BLE GATT write failed (0x{hr & 0xFFFFFFFF:08X}) - is HC-05 powered on?")

    def close(self):
        self._closed = True
        self._stop.set()
        h = self._handle
        evt_h = self._evt_handle
        bt = self._bt
        sub_t = self._sub_thread
        self._handle = None
        self._evt_handle = None
        self._sub_thread = None

        def _cleanup():
            if sub_t and sub_t.is_alive():
                sub_t.join(timeout=4.0)
            with self._io_lock:
                if evt_h and bt:
                    try:
                        bt.BluetoothGATTUnregisterEvent(evt_h, 0)
                    except Exception:
                        pass
                if h:
                    try:
                        kernel32.CloseHandle(h)
                    except Exception:
                        pass

        if h or evt_h:
            threading.Thread(target=_cleanup, daemon=True).start()


class WinSerial:
    def __init__(self):
        self.handle = None

    @property
    def is_open(self):
        return self.handle is not None

    def open(self, port: str, baud: int = 115200, dtr: bool = True):
        self.close()
        dev = f"\\\\.\\{port}"
        h = kernel32.CreateFileW(
            dev, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None
        )
        if h == INVALID_HANDLE_VALUE or not h:
            err = ctypes.get_last_error()
            raise OSError(err, f"Cannot open {port} (WinError {err}). Close Arduino Serial Monitor if open.")

        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if kernel32.GetCommState(h, ctypes.byref(dcb)):
            dcb.BaudRate = baud
            dcb.ByteSize = 8
            dcb.Parity = 0
            dcb.StopBits = 0
            # Keep safe flags for Bluetooth BthModem drivers while turning off hardware/XON flow control.
            dcb.fFlags = (dcb.fFlags & ~0x333E) | 0x0001 | (0x0010 if dtr else 0) | 0x1000
            if not kernel32.SetCommState(h, ctypes.byref(dcb)):
                # Fallback: retry with existing flags if BT driver rejects DTR/RTS bits.
                kernel32.GetCommState(h, ctypes.byref(dcb))
                dcb.BaudRate = baud
                kernel32.SetCommState(h, ctypes.byref(dcb))

        timeouts = COMMTIMEOUTS()
        timeouts.ReadIntervalTimeout = 20
        timeouts.ReadTotalTimeoutMultiplier = 0
        timeouts.ReadTotalTimeoutConstant = 60
        timeouts.WriteTotalTimeoutMultiplier = 0
        timeouts.WriteTotalTimeoutConstant = 200
        kernel32.SetCommTimeouts(h, ctypes.byref(timeouts))
        kernel32.PurgeComm(h, 0x000F)
        self.handle = h

    @property
    def tx_uuid(self) -> int:
        return self._tx_uuid

    def cycle_tx_char(self) -> int:
        if len(self._tx_chars) < 2:
            return self._tx_uuid
        uuids = sorted(self._tx_chars.keys())
        idx = (uuids.index(self._tx_uuid) + 1) % len(uuids) if self._tx_uuid in uuids else 0
        self._tx_uuid = uuids[idx]
        self._tx_char = self._tx_chars[self._tx_uuid]
        return self._tx_uuid

    def read_chunk(self, size: int = 512) -> bytes:
        if not self.handle:
            return b""
        buf = ctypes.create_string_buffer(size)
        read = wintypes.DWORD(0)
        ok = kernel32.ReadFile(self.handle, buf, size, ctypes.byref(read), None)
        if not ok:
            raise OSError(ctypes.get_last_error(), "Serial read error")
        return buf.raw[: read.value]

    def write(self, data: bytes):
        if not self.handle:
            return
        written = wintypes.DWORD(0)
        ok = kernel32.WriteFile(
            self.handle, data, len(data), ctypes.byref(written), None
        )
        if not ok:
            raise OSError(ctypes.get_last_error(), "Serial write error")

    def close(self):
        if self.handle:
            kernel32.CloseHandle(self.handle)
            self.handle = None


# ---------------------------------------------------------------------------
# Firmware State Names & Maze Reconstruction Engine (matches CourseMap.cpp)
# ---------------------------------------------------------------------------
STATE_NAMES = {
    0: "Idle",
    1: "WhiteSample",
    2: "BlackSample",
    3: "Follow",
    4: "Probe",
    5: "Pivot",
    6: "Parking",
    7: "AlignJunction",
    8: "BackOff",
    9: "Finished",
    10: "Fault",
}

TURN_NAMES = {0: "S (Straight)", 1: "R (Right)", 2: "B (U-Turn)", 3: "L (Left)"}
TURN_SHORT = {0: "S", 1: "R", 2: "B", 3: "L"}
# Directions: 0=North, 1=East, 2=South, 3=West
DX = (0, 1, 0, -1)
DY = (-1, 0, 1, 0)


def exits_str(exits_mask: int) -> str:
    parts = []
    if exits_mask & (1 << 3):
        parts.append("L")
    if exits_mask & (1 << 0):
        parts.append("S")
    if exits_mask & (1 << 1):
        parts.append("R")
    return "".join(parts) if parts else "DeadEnd"


def fit_corridors(nodes, edges):
    """Fit one coordinate per straight corridor. Keep raw odometry for matching."""
    layout = [dict(n) for n in nodes]
    for axis, delta in (("x", DX), ("y", DY)):
        parent = list(range(len(nodes)))

        def group(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        # North/south edges share x, east/west share y.
        for e in edges:
            if not delta[e["dir_u"]]:
                parent[group(e["v"])] = group(e["u"])
        fixed = group(0)
        groups = sorted({group(i) for i in parent} - {fixed})
        index = {g: i for i, g in enumerate(groups)}
        size = len(groups)
        # Weighted least squares for observed lengths, anchored at START.
        rows = [[0.0] * (size + 1) for _ in groups]
        for e in edges:
            d = delta[e["dir_u"]]
            if not d:
                continue
            u, v = group(e["u"]), group(e["v"])
            weight = e["count"] / max(1, e["cm"])
            for a, b, sign in ((u, v, -d), (v, u, d)):
                if a != fixed:
                    row = rows[index[a]]
                    row[index[a]] += weight
                    if b != fixed:
                        row[index[b]] -= weight
                    row[-1] += sign * weight * e["cm"]
        for i, row in enumerate(rows):
            divisor = row[i]
            if abs(divisor) < 1e-10:
                return nodes
            rows[i] = [x / divisor for x in row]
            for j, other in enumerate(rows):
                if i != j and other[i]:
                    rows[j] = [x - other[i]*y for x, y in zip(other, rows[i])]
        for i, n in enumerate(layout):
            g = group(i)
            n[axis] = 0 if g == fixed else rows[index[g]][-1]
    return layout


def decode_plan(line):
    """Verify the Nano's compact stop-time record before trusting any leg."""
    m = re.fullmatch(r"Plan ((?:[A-D][0-9]{1,3}){0,47})G([0-9]{1,3})#([0-9]{1,5})", line)
    if not m:
        return None
    legs = tuple((int(cm), ord(turn)-65) for turn, cm in re.findall(r"([A-D])([0-9]+)", m[1]))
    goal = int(m[2])
    if not 1 <= goal <= 255 or any(not 1 <= cm <= 255 for cm, _ in legs):
        return None
    data = bytes([len(legs)] + [x for cm, turn in legs for x in (turn, cm)] + [goal])
    return (legs, goal) if binascii.crc_hqx(data, 0xffff) == int(m[3]) else None


def close_cm(a, b):
    return abs(a-b) <= max(4, b*0.20)



def direction(degrees):
    """Clockwise from the start heading in screen coordinates."""
    return -1j * cmath.exp(1j * math.radians(degrees))


def angular_path(start, heading, distance, bends):
    path = [(0, start)]
    for cm, degrees in bends:
        if 0 < cm < distance:
            start += direction(heading) * (cm - path[-1][0])
            path.append((cm, start))
            heading += degrees
    path.append((distance, start + direction(heading) * (distance - path[-1][0])))
    return path


def angle_edit(step, length, turn, bends, join):
    """Validate UI values and optional PC annotations in exported text logs."""
    def number(value, low, high):
        n = float(value)
        if not low <= n <= high:
            raise ValueError(f"Enter a value from {low:g} to {high:g}.")
        return n

    angle = None if turn == "" else number(turn, -180, 180)
    anchor = None if join == "" else int(join)
    if anchor is not None and not -1 <= anchor < step-1:
        raise ValueError("Use an earlier step, 0 for START, or -1 to keep this point separate.")
    corners = None
    if bends:
        corners = []
        if bends.lower() != "none":
            for token in bends.split(","):
                if token.count(":") != 1:
                    raise ValueError("Use distance:angle pairs, for example 12:30, 25:-40.")
                cm, degrees = token.split(":")
                pos = number(cm, 0, length)
                if not (corners[-1][0] if corners else 0) < pos < length:
                    raise ValueError("Bend distances must increase and lie inside the incoming leg.")
                corners.append((pos, number(degrees, -180, 180)))
    return angle, corners, anchor


# The first two indices also identify grid and continuous-angle views in old logs.
ANGLE_MODES = ("Grid only", "Raw angles", "Auto angles")


class AngleTrace:
    """Display-only path by visit, independent of the Nano's four-direction graph."""

    def __init__(self, tracker, quarter_ms, auto=False):
        self.auto = auto
        self.pivot_masks = {}
        self.open_pivot = None
        self.new_drive = tracker.new_drive
        self.pivot_range = tracker.pivot_range(1)
        self.quarter_ms = quarter_ms
        # Wheel commands are now physical PWM. The tested profile uses a
        # moving intercept of 70 on each side at 150 PWM counter-rotation.
        self.spin_delta = 300 if self.new_drive else 340
        self.steer_delta = 160 if self.new_drive else 340
        self.points = [0j]
        self.headings = [0.0]
        self.turns = [0.0]
        self.sources = ["START"]
        self.paths = [[]]
        self.links = {}
        self.bends = {}
        self.pivots = {}
        self.steps = tracker.snapshots
        self.edits = tracker.angle_edits
        self.drift = tracker.drift_visits() if auto else set()
        self.read_motion(tracker.frames)
        if auto and self.new_drive and not tracker.replay:
            self.recovered_bends(tracker.frames)
        for i, snap in enumerate(self.steps[1:], 1):
            self.add_step(i, snap)
        # Keep the normal graph layout (including its loop alignment and
        # unexplored exits) for a grid run. Switch only on positive evidence.
        self.mixed = bool(self.drift or self.edits or any(self.bends.values()) or
                          any(abs(turn) not in (0, 90, 180) for turn in self.turns))

    def read_motion(self, frames):
        # A legacy replay commits the junction after the spin. Dry runs
        # and indexed replays commit before it. Ignore sweep/parking PWM.
        span = []
        def finish_span():
            if len(span) >= 3 and (not self.auto or span[-1][0] > span[0][0]):
                yaw = sum(d for _, d in span) * 80 * 90 / (self.steer_delta * self.quarter_ms)
                if 18 <= abs(yaw) <= 120:
                    if self.auto:
                        if abs(abs(yaw)-45) <= 8:
                            yaw = math.copysign(45, yaw)
                        elif abs(abs(yaw)-90) <= 12:
                            yaw = math.copysign(90, yaw)
                    self.bends.setdefault(leg, []).append((span[len(span)//2][0], yaw))
            span.clear()

        leg = 0
        settled = set()
        for step, packet, offset in frames:
            if (packet and packet[0] == 3 and packet[1] & 0x18 and
                    abs(packet[2]) <= 20 and offset >= 3):
                settled.add(step)
            delta = packet[3]-packet[4] if packet else 0
            if packet and packet[0] == 5:
                key = step + int(offset > 0)
                self.open_pivot = key
                if packet[3]*packet[4] < 0:
                    self.pivots.setdefault(key, []).append(delta)
                    self.pivot_masks.setdefault(key, []).append(packet[1])
            elif packet:
                self.open_pivot = None
            # Only sustained same-direction corrections away from the
            # previous junction qualify as a possible unreported bend.
            strong = (packet and packet[0] == 3 and min(packet[3:5]) > 0
                      and abs(delta) >= 70 and abs(packet[2]) >= 32 and offset >= 5)
            if strong and self.auto:
                # Reject line loss, broad junctions and counter-steering.
                strong = packet[1] not in (0, 255) and delta * packet[2] > 0
                # Steering immediately after a pivot is often settling,
                # especially when one side of the array stays on the tape.
                if self.new_drive and step and step not in settled:
                    strong = False
            if span and (not strong or step+1 != leg or delta * span[-1][1] <= 0
                         or not 0 <= offset-span[-1][0] <= 4):
                finish_span()
            if strong:
                leg = step+1
                span.append((offset, delta))
        finish_span()

    def recovered_bends(self, frames):
        """Older ALT firmware could drive two legs but report only one J.
        Mark a likely bend for display only. Never insert a route decision.
        """
        prev = None
        sweep = None
        for step, packet, cm in frames:
            if not packet or packet[0] != 3:
                prev = sweep = None
                continue
            _, mask, err, left, right, _ = packet
            if sweep:
                leg, at, sign, n, returned = sweep
                pair = 3 if sign < 0 else 192
                if leg != step+1 or abs(cm-at) > 3:
                    sweep = None
                elif left*right < 0 and sign*left > 0:
                    sweep = leg, at, sign, n+1, returned or mask & pair == pair
                else:
                    # A new J near this point already accounts for the turn.
                    # A brief brush, failed search or reverse sweep does not.
                    if (3 <= n <= 6 and returned and mask & 24 == 24 and
                            mask & 195 == 0 and min(left, right) >= 0 and leg < len(self.steps)):
                        snap = self.steps[leg]
                        length = snap.get("junction", (snap.get("goal_cm", 0),))[0]
                        if length >= at+6:
                            bends = self.bends.get(leg, [])
                            # Strong steering just before the sweep belongs to this turn.
                            self.bends[leg] = [(x,y) for x,y in bends if abs(x-at)>24]
                            self.bends[leg].append((at, 90.0*sign))
                            self.bends[leg].sort()
                    sweep = None
            if (not sweep and prev and mask == 0 and left*right < 0 and
                    err*left > 0 and abs(err)>68 and prev[1] == (3 if err<0 else 192)):
                leg = step+1
                sweep = leg, cm, (-1 if err<0 else 1), 1, False
                if leg < len(self.steps):
                    length, exits, move, _ = self.steps[leg].get("junction", (0,0,0,True))
                    if abs(length-cm)<=3 and exits == 1 << move and move == (3 if err<0 else 1):
                        # The Nano logged this recovery itself. Remove the
                        # approach correction, keeping the actual J and P.
                        self.bends[leg] = [(x,y) for x,y in self.bends.get(leg, []) if abs(x-cm)>24]
                        if not self.bends[leg]:
                            self.bends.pop(leg)
            prev = packet

    def estimate(self, i, move, snap):
        if i in self.drift:
            return 0.0, "possible drift, heading estimated"
        if move == 0:
            return 0.0, "straight"
        if move == 2:
            return 180.0, "U-turn"
        sign = 1 if move == 1 else -1
        ms = snap.get("pivot_ms")
        if self.auto and ms is not None and not self.pivot_range[0] <= ms <= self.pivot_range[1]:
            # Outside the Nano lock window the pivot may be a failed turn.
            return sign*90.0, "90 deg assumed"
        if ms and 0 < ms <= self.pivot_range[1]:
            angle = ms * 90 / self.quarter_ms
            source = f"~{ms} ms pivot"
        else:
            samples = self.pivots.get(i, [])
            # Integrate only real counter-rotation. Account for the ALT
            # replay speed boost relative to the 170 PWM trial pivot.
            if len(samples) < 2 or any(sign*d <= 0 for d in samples):
                return sign*90.0, "90 deg assumed"
            if self.auto:
                # Counting packets alone would make a partially received or
                # still-running 90-degree turn look like a diagonal. Require a
                # sweep from off-centre back towards the two centre sensors.
                masks = self.pivot_masks[i]
                if (i == self.open_pivot or not (3 <= len(samples) <= 6 if self.new_drive else 5 <= len(samples) <= 13)
                        or all(m & 0x18 for m in masks[:-1])
                        or (masks[-1] & 0x18) == 0 or masks[-1] == 255):
                    return sign*90.0, "90 deg assumed"
            if self.new_drive and any(abs(delta) >= 390 for delta in samples):
                # The paired trial's quarter-turn time includes the launch boost.
                # Scaling again by the old 150 PWM would exaggerate the angle.
                elapsed = len(samples) * 80
                if self.auto and abs(elapsed - self.quarter_ms) <= 80:
                    return sign*90.0, "90 deg assumed"
                angle = elapsed * 90 / self.quarter_ms
            else:
                angle = sum(abs(d) for d in samples) * 80 * 90 / (self.spin_delta * self.quarter_ms)
            source = "motor estimate"
        if self.auto:
            # Reacquisition and the 80 ms packet interval stretch short turns.
            # Test 5: a 559 ms loaded T looked like 135 degrees against
            # the initial 340 ms reference. With both arms present, a slow
            # spin alone is weak evidence of an obtuse exit. Keep explicit
            # angles, short diagonal sweeps and one-sided corners available.
            if (self.new_drive and snap.get("junction", (0, 0))[1] & 10 == 10
                    and angle > 55):
                return sign*90.0, "90 deg assumed"
            if 35 <= angle <= 63:
                angle = 45
            elif 119 <= angle <= 155:
                angle = 135
            elif 63 < angle < 119:
                angle = 90
            else:
                return sign*90.0, "90 deg assumed"
        return sign * min(180.0, angle), source

    def add_step(self, i, snap):
        goal = "goal_cm" in snap
        cm, _, move, _ = snap.get("junction", (snap.get("goal_cm", 0), 0, 0, False))
        length = max(1, cm)
        turn, corners, join = self.edits.get(i, (None, None, None))
        if corners is not None:
            self.bends[i] = corners
        path = angular_path(self.points[-1], self.headings[-1], length, self.bends.get(i, []))
        auto_join = not goal and join is None
        if auto_join:
            # Trace a recognised reversal back to the previous vertex, even
            # on a bent leg. For other loops require a unique close endpoint.
            if (i >= 2 and abs(self.turns[-1]) == 180 and corners is None
                    and close_cm(length, self.paths[-1][-1][0])):
                last = self.paths[-1]
                path = [((1-s/last[-1][0])*length, p) for s,p in reversed(last)]
                join = i-2
            elif i >= 3:
                tolerance = min(5.0, length*0.13)
                near = {self.links.get(k, k) for k in range(i-2)
                        if abs(self.points[k]-path[-1][1]) <= tolerance}
                if len(near) == 1:
                    join = near.pop()
        # A slight endpoint correction at a loop must not rotate every
        # subsequent corridor away from its snapped heading.
        approach = path
        if join is not None and join >= 0 and abs(self.points[join]-self.points[-1]) > 0.01:
            # Distribute the small endpoint residual over the incoming leg.
            self.links[i] = self.links.get(join, join)
            correction = self.points[join] - path[-1][1]
            path = [(s, p + correction*(s/length)) for s,p in path]
        self.paths.append(path)
        self.points.append(path[-1][1])
        if not (self.auto and auto_join):
            approach = path
        heading = math.degrees(cmath.phase(approach[-1][1] - approach[-2][1])) + 90
        degrees, source = self.estimate(i, move, snap)
        if turn is not None:
            degrees, source = turn, "manual"
        self.turns.append(degrees)
        self.sources.append("END" if goal else source)
        self.headings.append(heading + degrees)

    def pose(self, step, offset):
        """Return the travelled polyline and current heading, including mid-leg bends."""
        if offset <= 0:
            return [self.points[step]], self.headings[step]
        if step+1 < len(self.paths):
            path = self.paths[step+1]
        else:
            path = angular_path(self.points[step], self.headings[step], offset,
                                self.bends.get(step+1, []))
        trace = [path[0][1]]
        for (s, p), (end, q) in zip(path, path[1:]):
            hd = math.degrees(cmath.phase(q-p)) + 90
            if offset <= end:
                trace.append(p + (q-p)*(offset-s)/(end-s))
                break
            trace.append(q)
        return trace, hd

    def label(self, i):
        if i == 0 or "goal_cm" in self.steps[i]:
            return self.sources[i]
        tag = f"{self.turns[i]:+.1f}\N{DEGREE SIGN} ({self.sources[i]})"
        if i in self.links:
            tag += f"   /   returns to #{self.links[i]}"
        return tag


def format_angle_edit(values):
    angle, bends, anchor = values
    corners = "" if bends is None else ", ".join(f"{s:g}:{d:g}" for s,d in bends) or "none"
    return ("" if angle is None else f"{angle:g}", corners, "" if anchor is None else str(anchor))


class MazeTracker:
    """Reconstructs how the Arduino's CourseMap perceives nodes, edges, and anomalies."""

    def __init__(self, replay=False):
        self.replay = replay
        self.reset()

    def drift_visits(self):
        """Only flag a repeated alternating sequence with weak optical evidence.

        Keep Nano events, turn choices and all original frames intact. Grid and
        manual angle views still expose the actual recorded decisions.
        """
        if not self.new_drive or self.replay:
            return set()
        errors, probes = {}, {}
        for step, packet, _ in self.frames:
            if not packet:
                continue
            if packet[0] == 3:
                errors[step+1] = packet[2]
            elif packet[0] == 4:
                probes.setdefault(step+1, []).append(packet[1])
        flagged, series = set(), []
        previous = None
        for i, snap in enumerate(self.snapshots):
            cm, exits, move, inferred = snap.get("junction", (0, 0, 0, True))
            masks = probes.get(i, ())
            side = 1 if move == 1 else -1
            weak = (not inferred and move in (1, 3) and exits == 1 << move
                    and 0 < cm <= 20 and len(masks) >= 2
                    and side*errors.get(i, 0) >= 35
                    and not any(m & (0x0f if side > 0 else 0xf0) for m in masks)
                    and self.angle_edits.get(i, (None,))[0] is None)
            if not weak or previous == move:
                series = []
            if weak:
                series.append(i)
                if len(series) >= 3:
                    flagged.update(series[-3:])
            previous = move
        return flagged

    def pivot_range(self, turn):
        if self.new_drive:
            return (330, 1650) if turn == 2 else (150, 685)  # dead ends and late centre-tip locks
        return (895, 2100) if turn == 2 else (435, 1050)

    def reset(self):
        self.new_drive = False  # retain original timing until the profile is identified
        self.profile_known = False
        self.frames = []  # (snapshot index, sensor packet, forward offset in cm)
        self.previous = None
        self.leg_peak = 0
        self.probe_start = None
        self.pivot_samples = 0
        self.pivot_direction = None
        self.inferred = 0
        self.partial = False
        self.expected = None
        self.duration = None
        self.started = False
        self.bad_packets = 0
        self.ended = False
        self.misses = {}
        self.probe_masks = []
        self.spin_changed = False
        self.pending_return = False
        self.have_samples = False
        # nodes: id -> dict(x, y, exits_abs, next=[None]*4, visits=1, is_goal=False)
        self.nodes = [
            {"id": 0, "x": 0, "y": 0, "exits": 1 << 0, "next": [None] * 4, "visits": 1, "goal": False}
        ]
        self.edges = []  # list of dict(u, v, dir_u, cm, count)
        self.markers = []  # dict(x, y, kind, text) for LineSearch / Resync / Stop / Pivot
        self.snapshots = []  # list of step dicts for slider replay
        self.current = 0
        self.heading = 0  # 0=N, 1=E, 2=S, 3=W
        self.route_seq = []
        self.route_lengths = []
        self.reference = ()
        self.split_probe = False
        self.from_trial = 0
        self.borrowed_length = False
        self.start_unknown = False
        self.orientation_offset = 0
        self.angle_edits = {}
        self.revisit_gap = None
        self.follow_gap = None
        self.plan = None
        self.indexed = []
        self.source = ""
        self.missing_header = False
        self.resync_count = 0
        self.pending_resync = False
        self.search_count = 0
        self.pivot_warning_count = 0
        self.last_move = None
        self.finished = False
        self.goal_node = None
        self.record_snapshot("START (0, 0)")

    def clone_state(self):
        return (
            [
                {
                    "id": n["id"],
                    "x": n["x"],
                    "y": n["y"],
                    "exits": n["exits"],
                    "next": list(n["next"]),
                    "visits": n["visits"],
                    "goal": n["goal"],
                }
                for n in self.nodes
            ],
            [dict(e) for e in self.edges],
            [dict(m) for m in self.markers],
            self.current,
            self.heading,
            list(self.route_seq),
        )

    def record_snapshot(self, label: str):
        nodes, edges, markers, cur, hd, seq = self.clone_state()
        if len(edges) >= len(nodes):
            nodes = fit_corridors(nodes, edges)
        self.frames.append((len(self.snapshots), None, 0))
        self.snapshots.append(
            {
                "label": label,
                "nodes": nodes,
                "edges": edges,
                "markers": markers,
                "current": cur,
                "heading": hd,
                "route": seq,
            }
        )

    def add_edge(self, u: int, d_u: int, v: int, cm: int):
        rev = (d_u + 2) & 3
        self.nodes[u]["next"][d_u] = v
        self.nodes[v]["next"][rev] = u
        for e in self.edges:
            if (e["u"] == u and e["v"] == v and e["dir_u"] == d_u) or (
                e["u"] == v and e["v"] == u and e["dir_u"] == rev
            ):
                e["count"] += 1
                if self.pending_resync:
                    # The firmware rejected this observation. Preserve the
                    # old length and show the raw new reading on the visit.
                    e["estimated"] = True
                else:
                    e["cm"] = (e["cm"] + cm + 1) // 2
                return
        self.edges.append({"u": u, "v": v, "dir_u": d_u, "cm": cm, "count": 1})

    def loop_match(self, nx, ny, rev, ports, cm):
        # Mirror CourseMap::arrive. Drift scales with the length around the
        # loop, not with distance from START. Prefer compatible exit masks.
        lengths = {}
        for e in self.edges:
            lengths[e["u"], e["v"]] = lengths[e["v"], e["u"]] = e["cm"]
        dist = {self.current: 0}
        todo = [(0, self.current)]
        while todo:
            cost, u = heapq.heappop(todo)
            if cost != dist[u]:
                continue
            for v in self.nodes[u]["next"]:
                if v is None:
                    continue
                alt = cost + lengths[u, v]
                if alt < dist.get(v, math.inf):
                    dist[v] = alt
                    heapq.heappush(todo, (alt, v))
        best = (math.inf, None)
        for n in self.nodes:
            i = n["id"]
            if i in (0, self.current) or n["goal"] or i not in dist:
                continue
            if n["next"][rev] is not None or n["exits"].bit_count() <= 1:
                continue
            ex, ey = abs(nx - n["x"]), abs(ny - n["y"])
            tolerance = min(20, 4 + math.ceil((dist[i] + cm) / 10))
            if max(ex, ey) <= tolerance:
                score = ex + ey + 3 * (n["exits"] ^ ports).bit_count()
                best = min(best, (score, i))
        return best[1]

    def on_junction(self, cm: int, exits_rel: int, move: int, inferred=False):
        self.leg_peak = 0
        self.probe_start = None
        self.previous = None
        self.probe_masks.clear()
        self.inferred += int(inferred)
        self.last_move = move
        u_node = self.nodes[self.current]
        rev = (self.heading + 2) & 3
        ports = 1 << rev
        for d in range(4):
            if exits_rel & (1 << d):
                ports |= 1 << ((self.heading + d) & 3)

        dest = u_node["next"][self.heading]
        if dest is not None:
            self.nodes[dest]["exits"] |= ports
            self.nodes[dest]["visits"] += 1
            self.add_edge(self.current, self.heading, dest, cm)
        else:
            nx = u_node["x"] + DX[self.heading] * max(1, cm)
            ny = u_node["y"] + DY[self.heading] * max(1, cm)
            # Replay does not report confirmed exits. Never invent a
            # shortcut by joining two nearby corners on that sparse evidence.
            best_id = None
            if not self.replay and exits_rel & 11:
                best_id = self.loop_match(nx, ny, rev, ports, cm)
            if best_id is not None:
                dest = best_id
                self.nodes[dest]["exits"] |= ports
                self.nodes[dest]["visits"] += 1
            else:
                dest = len(self.nodes)
                self.nodes.append(
                    {
                        "id": dest,
                        "x": nx,
                        "y": ny,
                        "exits": ports,
                        "next": [None] * 4,
                        "visits": 1,
                        "goal": False,
                    }
                )
            self.add_edge(self.current, self.heading, dest, cm)
            if self.pending_resync or self.borrowed_length or (inferred and not self.replay):
                self.edges[-1]["estimated"] = True
        self.borrowed_length = False

        here = self.nodes[dest]
        if self.pending_resync:
            self.pending_resync = False
            self.markers.append(dict(x=here["x"], y=here["y"], kind="RESYNC",
                                     text=f"MAP RESET! ({cm} cm)", node=dest,
                                     step=len(self.snapshots), offset=0))
        for d, neighbor in enumerate(here["next"]):
            key = (dest, d)
            if neighbor is not None or ports & (1 << d):
                self.misses.pop(key, None)
            elif here["exits"] & (1 << d):
                self.misses[key] = self.misses.get(key, 0) + 1
                if self.misses[key] >= 2:
                    here["exits"] &= ~(1 << d)
                    del self.misses[key]
        self.current = dest
        self.heading = (self.heading + move) & 3
        # Route reduction mirror (Route::append cancels Back)
        if len(self.route_seq) >= 2 and self.route_seq[-1] == 2:
            self.route_seq[-2] = (self.route_seq[-2] + 2 + move) % 4
            self.route_seq.pop()
            self.route_lengths.pop()
        else:
            self.route_seq.append(move)
            self.route_lengths.append(cm)

        label = f"J#{len(self.snapshots)}: cm={cm} exits={exits_str(exits_rel)} move={TURN_SHORT.get(move, move)}"
        if inferred:
            label = f"Estimated {cm} cm  {TURN_NAMES[move]}"
        self.record_snapshot(label)
        self.snapshots[-1]["junction"] = (cm, exits_rel, move, inferred)

    def with_insertions(self, inserts):
        """Refit the graph without synthesizing sensor packets or editing the raw log."""
        fixed = MazeTracker(self.replay)
        fixed.new_drive = self.new_drive
        for key in ("duration", "expected", "have_samples", "bad_packets", "missing_header",
                    "start_unknown", "plan", "orientation_offset", "previous", "indexed"):
            setattr(fixed, key, getattr(self, key))
        fixed.partial = True
        old_steps = {0: 0}
        shift = 0
        for i, (idx, packet, offset) in enumerate(self.frames):
            shift += len(inserts.get(i, ()))
            for cm, exits, move in inserts.get(i, ()):
                fixed.borrowed_length = True
                fixed.on_junction(cm, exits, move, True)
            if packet is not None:
                fixed.frames.append((len(fixed.snapshots)-1, packet, offset))
            elif idx:
                snap = self.snapshots[idx]
                if "junction" in snap:
                    fixed.on_junction(*snap["junction"])
                    if "pivot_ms" in snap:
                        fixed.snapshots[-1]["pivot_ms"] = snap["pivot_ms"]
                elif "goal_cm" in snap:
                    fixed.on_finish(snap["goal_cm"])
                if idx in self.angle_edits:
                    angle, bends, anchor = self.angle_edits[idx]
                    if anchor is not None and anchor >= 0:
                        anchor = old_steps[anchor]
                    fixed.angle_edits[idx+shift] = angle, bends, anchor
                old_steps[idx] = idx+shift
        fixed.ended = self.ended
        return fixed

    def repair_return(self, legs):
        """A skipped return plus a corner can otherwise connect a new edge to START."""
        if not self.revisit_gap or self.markers or not self.finished or self.start_unknown:
            return self
        frame, dest, hd, exits, measured = self.revisit_gap
        prev = self.snapshots[self.frames[frame-1][0]]
        first = next(s for s in self.snapshots if s["current"] == dest)
        k = len(first["route"]) - 1
        if k < 1 or k+2 >= len(legs) or prev["current"] == dest:
            return self
        # Require matching approach, known return distance and visible exit.
        prior = self.snapshots[self.snapshots.index(first)-1]["heading"]
        turn = (prior + legs[k][1] - hd) % 4
        length = next(e["cm"] for e in prev["edges"]
                      if {e["u"], e["v"]} == {dest, prev["current"]})
        if not (exits & (1 << turn)) or not close_cm(measured, length):
            return self
        corner_cm, corner = legs[k+1]
        if corner not in (1, 3):
            return self
        fixed = self.with_insertions({frame: [(length, exits, turn), (corner_cm, 1 << corner, corner)]})
        trace = list(zip(fixed.route_lengths, fixed.route_seq))
        if self.expected is None or len(trace) != self.expected or len(trace) < len(legs):
            return self
        if not all(a == b and close_cm(x, y) for (x,a),(y,b) in zip(trace[:k+3], legs[:k+3])):
            return self
        if any(s["current"] == 0 for s in fixed.snapshots[1:]):
            return self
        fixed.source = "Trial gap estimated from return and replay"
        return fixed

    def repair_legacy(self, trial):
        # Old packets have no step number. Require an actual reset mid-leg,
        # a matching count and the same turns/distances on both sides.
        if not self.follow_gap or self.markers or not self.finished or not self.expected:
            return self
        frame, k = self.follow_gap
        ref = list(zip(trial.route_lengths, trial.route_seq))
        obs = list(zip(self.route_lengths, self.route_seq))
        missing = len(ref)-len(obs)
        if len(ref) != self.expected or not 1 <= missing <= 6 or k < 3 or len(obs)-k < 2:
            return self
        def match(a, b):
            return a[1] == b[1] and close_cm(a[0], b[0])
        if not all(match(a,b) for a,b in zip(obs[:k],ref[:k])):
            return self
        if not all(match(a,b) for a,b in zip(obs[k:],ref[k+missing:])):
            return self
        extras = [(cm, 1 << turn, turn) for cm, turn in ref[k:k+missing]]
        fixed = self.with_insertions({frame: extras})
        fixed.start_unknown = False  # The complete prefix agrees with START.
        fixed.source = f"{missing} missing decisions estimated from trial"
        return fixed

    def indexed_sample(self, index, values):
        """For a known plan, position the arrow by step rather than by pivot timing."""
        legs, _ = self.plan
        completed = len(self.snapshots)-1
        while completed < index:
            cm, turn = legs[completed]
            if completed+1 < index:
                self.borrowed_length = self.partial = True
            exits = self.observed_exits() if completed+1 == index else 0
            self.on_junction(cm, exits | (1 << turn), turn)
            completed += 1
        if values is None:
            return
        state, mask, _, _, _, cm = values
        if state == 4:
            if not self.probe_masks:
                self.probe_start = cm
            self.probe_masks.append(mask)
        elif state == 3:
            self.probe_masks.clear()
            self.probe_start = None
        self.previous = values
        self.frames.append((completed, values, 0 if state == 5 else cm))

    def indexed_map(self):
        """Use actual Nano decision numbers, even across long gaps or straight passes."""
        if not self.plan or not self.indexed or not self.duration:
            return self
        legs, goal = self.plan
        if self.indexed[-1][0] > len(legs) or self.markers:
            return self
        fixed = MazeTracker(True)
        fixed.new_drive = self.new_drive
        fixed.plan, fixed.duration, fixed.expected = self.plan, self.duration, len(legs)
        fixed.partial = self.partial or self.missing_header
        fixed.bad_packets, fixed.have_samples = self.bad_packets, True
        fixed.source = "Nano route verified   |   Distances estimated"
        fixed.indexed = self.indexed
        if len(self.snapshots)-int(self.finished)-1 == len(legs):
            fixed.angle_edits = self.angle_edits.copy()
        fixed.missing_header = self.missing_header
        for index, values in self.indexed:
            fixed.indexed_sample(index, values)
        if self.indexed[-1][0] < len(legs):
            fixed.partial = True
            fixed.indexed_sample(len(legs), None)
        fixed.on_finish(goal+7)
        return fixed

    def trial_continuation(self):
        # Only borrow distances when three consecutive turns AND their
        # lengths match a single location in the trial's reduced trace.
        if len(self.route_seq) < 3:
            return ()
        recent = list(zip(self.route_lengths[-3:], self.route_seq[-3:]))
        matches = []
        for i in range(3, len(self.reference)):
            if all(m == other and abs(cm-length) <= max(4, length*0.2)
                   for (cm, m), (length, other) in zip(recent, self.reference[i-3:i])):
                matches.append(i)
        return self.reference[matches[0]:] if len(matches) == 1 else ()

    def align_partial_trial(self, trial):
        # Missing START on a spur leaves the trial in a local coordinate
        # system. Rotate only when a common stretch identifies its heading.
        if not trial.start_unknown or self.start_unknown:
            return
        matches = []
        for i in range(len(trial.route_seq)):
            for j in range(len(self.route_seq)):
                length = 0
                for a, b in zip(range(i, len(trial.route_seq)), range(j, len(self.route_seq))):
                    cm = trial.route_lengths[a]
                    if (trial.route_seq[a] != self.route_seq[b] or
                            abs(cm - self.route_lengths[b]) > max(4, cm*0.2)):
                        break
                    length += 1
                if length >= 3:
                    offset = (sum(self.route_seq[:j])-sum(trial.route_seq[:i])) % 4
                    matches.append((length, offset))
        if matches:
            longest = max(matches)[0]
            offsets = {d for length, d in matches if length == longest}
            if len(offsets) == 1:
                trial.orientation_offset = offsets.pop()

    def observed_exits(self):
        # Ignore a one-frame edge flash. Use the tail of the probe to
        # distinguish a continuing centre line from the width of a crossbar.
        masks = self.probe_masks
        left = sum((m & 0x03) == 0x03 for m in masks) >= 2
        right = sum((m & 0xc0) == 0xc0 for m in masks) >= 2
        forward = len(masks) >= 2 and all(m & 0x18 for m in masks[-2:])
        return (left << 3) | (right << 1) | int(forward)

    def sample(self, values, index=None):
        """Replay sends no J/P/G events. Infer legs from state and odometry resets."""
        state, mask, err, left, right, cm = values
        if self.ended:
            return
        if self.indexed and index is None:
            self.bad_packets += 1
            return
        self.have_samples = True
        prev = self.previous
        if index is not None:
            if ((self.indexed and index < self.indexed[-1][0]) or
                    (self.expected is not None and index > self.expected)):
                self.bad_packets += 1
                return
            if index > (self.indexed[-1][0] if self.indexed else 0) + 1:
                self.partial = True
            self.indexed.append((index, values))
            if self.plan:
                self.indexed_sample(index, values)
                return
        if prev and state == prev[0] == 3 and cm+4 < prev[5] and cm > 4:
            # Missing whole sections of a legacy replay, not a jittery sensor.
            self.partial = True
            self.follow_gap = (len(self.frames), len(self.route_seq))
            self.leg_peak = 0
        if not self.replay and prev and state == prev[0] == 4 and cm > prev[5]+4:
            # A known return corridor followed by a jump between probes.
            # Keep the raw evidence until a later route confirms the gap.
            dest = self.nodes[self.current]["next"][self.heading]
            if dest not in (None, 0) and len(self.probe_masks) >= 3:
                self.revisit_gap = (len(self.frames), dest, self.heading, self.observed_exits(), prev[5])
        if prev and state == prev[0] == 4 and cm < prev[5]:
            # A probe counter cannot run backwards. A gap can hide a whole
            # turn between two probes. Only infer it at a forced corner.
            self.partial = True
            exits = self.observed_exits()
            if exits in (2, 8) and len(self.probe_masks) >= 4 and mask & 0xc3:
                self.on_junction(self.leg_peak, exits, 1 if exits == 2 else 3, True)
                self.split_probe = True
            self.probe_start = cm
            self.probe_masks.clear()
            self.leg_peak = 0
        if state == 4:
            self.probe_masks.append(mask)
        if prev and state in (3, 4) and cm > prev[5]+4:
            self.partial = True
        if not self.started and prev is None and len(self.nodes) == 1:
            if state in (4, 5, 6) or cm > 4:
                self.start_unknown = self.partial = True
            self.started = True
        if state == 5:
            if self.pivot_samples == 0 and left != right:
                if self.replay and left * right < 0 and (self.split_probe or not self.probe_masks):
                    turn = 1 if left > right else 3
                    ref = self.trial_continuation()
                    if self.split_probe:
                        # A complete corridor may be absent. Only bridge one
                        # if the observed turn AND distance match after it,
                        # and they cannot be explained by the next leg alone.
                        fits = [i for i, (length, m) in enumerate(ref[:2])
                                if m == turn and abs(length-self.leg_peak) <= max(4, length*0.2)]
                        if fits == [1] and ref[0][1] != 2:
                            length, missing = ref[0]
                            peak, masks = self.leg_peak, self.probe_masks[:]
                            self.borrowed_length = True
                            self.on_junction(length, 1 << missing, missing, True)
                            self.from_trial += 1
                            self.leg_peak, self.probe_masks = peak, masks
                    elif ref and ref[0][1] == turn and self.leg_peak and self.leg_peak < ref[0][0]:
                        self.borrowed_length = True
                        self.leg_peak = ref[0][0]
                        self.from_trial += 1
                self.split_probe = False
                self.pivot_direction = None
                self.spin_changed = False
            # Trial pause packets are in Pivot state but carry no rotation.
            if left != right:
                self.pivot_samples += 1
            if left * right < 0:
                direction = 1 if left > right else 3
                if self.pivot_direction is not None and self.pivot_direction != direction:
                    self.spin_changed = self.partial = True
                self.pivot_direction = direction
        else:
            if self.pivot_samples:
                if self.leg_peak and self.pivot_direction is not None:
                    # A dry J resets leg_peak before its pivot. Only recover
                    # an unreported turn when we actually saw an incoming leg.
                    # A late quarter can span nine 80 ms packets. At a real
                    # dead end there is no side probe before the U-turn.
                    threshold = (10 if self.probe_masks else 7) if self.new_drive else 14
                    move = 2 if self.pivot_samples >= threshold else self.pivot_direction
                    if self.replay and not self.probe_masks and move != 2:
                        self.partial = True
                    exits = 0 if move == 2 else self.observed_exits() | (1 << move)
                    self.on_junction(self.leg_peak, exits, move, True)
                elif self.leg_peak or self.replay:
                    self.partial = True
                self.pivot_samples = 0
            elif prev and state == 3 and cm <= 4 and self.leg_peak - cm >= 5:
                if prev[0] == 4:
                    # The stored straight pass resets the counter 5 cm early.
                    self.on_junction(self.leg_peak + (5 if self.replay else 0),
                                     self.observed_exits() | 1, 0, True)
                else:
                    self.partial = True
                    self.leg_peak = 0
            if state == 4 and (not prev or prev[0] != 4):
                self.probe_start = cm
            if state == 3:
                self.probe_start = None
                self.probe_masks.clear()
            self.leg_peak = max(self.leg_peak, cm)
        self.previous = values
        self.frames.append((len(self.snapshots)-1, values, self.leg_peak if state == 5 else cm))

    def finish_replay(self):
        # The box entry is at the probe reading plus the 66 mm sensor lead.
        # Parking alone is inconclusive. Require the firmware completion line.
        if self.ended:
            return
        if self.previous and self.previous[0] == 6 and self.probe_start is not None:
            self.on_finish(self.probe_start + 7)
        else:
            self.partial = True
        if self.expected is not None and len(self.route_seq) != self.expected:
            self.partial = True
        self.ended = True

    def mark_on_current_leg(self, cm_into_leg: int, kind: str, text: str):
        base = self.nodes[self.current]
        mx = base["x"] + DX[self.heading] * max(2, cm_into_leg)
        my = base["y"] + DY[self.heading] * max(2, cm_into_leg)
        self.markers.append({"x": mx, "y": my, "kind": kind, "text": text,
                             "step": len(self.snapshots)-1, "offset": max(2, cm_into_leg)})
        if self.snapshots:
            self.snapshots[-1]["markers"] = [dict(m) for m in self.markers]

    def on_pivot(self, ms, turn=None):
        # A live P line follows J. Use the original move, not the reduced
        # route, which may already have cancelled a dead-end excursion.
        turn = self.last_move if turn is None else turn
        if turn not in (1, 2, 3):
            return
        if self.spin_changed and turn in (1, 3) and self.pivot_range(1)[1] < ms <= self.pivot_range(2)[1]:
            # Opposite spin and a U-turn duration after a reported quarter
            # indicate missing messages. Check the next junction before
            # estimating a missing dead-end excursion from its return leg.
            self.pending_return = self.partial = True
            return
        if "junction" in self.snapshots[-1] and self.last_move == turn:
            self.snapshots[-1]["pivot_ms"] = ms
        low, high = self.pivot_range(turn)
        if not low <= ms <= high:
            self.partial = True
            self.pivot_warning_count += 1
            label = "Short" if ms < low else "Long"
            self.mark_on_current_leg(0, "WARN", f"{label} {TURN_SHORT[turn]} {ms} ms")

    def on_finish(self, cm):
        if self.finished:
            return
        start = self.nodes[self.current]
        dest = len(self.nodes)
        self.nodes.append(dict(id=dest, x=start["x"]+DX[self.heading]*cm,
                               y=start["y"]+DY[self.heading]*cm,
                               exits=1 << ((self.heading+2) & 3), next=[None]*4,
                               visits=1, goal=True))
        self.add_edge(self.current, self.heading, dest, cm)
        self.current = dest
        self.ended = self.finished = True
        self.nodes[self.current]["goal"] = True
        self.goal_node = self.current
        self.record_snapshot(f"END @ Node #{self.current}")
        self.snapshots[-1]["goal_cm"] = cm


# ---------------------------------------------------------------------------
# GUI Application
# ---------------------------------------------------------------------------
class MazeVisualizerApp:
    def __init__(self, root: tk.Tk, black_line: bool = False, *, alt_white: bool = False):
        self.root = root
        # Motor timing, route commands and map orientation belong to ALT.
        # Line colour affects calibration labels and the sensor display only.
        self.alt = black_line or alt_white
        self.black_line = black_line
        self.line_key = ("1 = black tape, 0 = white tile" if black_line
                         else "1 = white line, 0 = black floor")
        self.root.title("Pitlane Meshmerize ALT - Black tape on white tile" if black_line
                        else "Pitlane Meshmerize ALT - White line on black" if alt_white
                        else "Pitlane Meshmerize - Live Bluetooth / Log Maze Visualizer")
        self.root.geometry("1260x800")
        self.root.minsize(1020, 680)

        self.serial = WinSerial()
        self.rx_queue = queue.Queue()
        self.rx_stop = threading.Event()
        self.rx_thread = None

        self.trial = self.tracker = MazeTracker()
        self.replay = None
        self.play_job = None
        self.loading = False
        self.session_log = []
        self.view_step = 0
        self.follow_live = True
        # Initial heading in the two practice photos. Rotate is always available.
        self.rot_quads = 1 if self.alt else 0
        self.live_telem_on = False
        self.live_cm = 0
        self.live_state = 0
        self.live_mask = 0
        self.live_err = 0
        self.live_l = 0
        self.live_r = 0

        # Competition maps use only straight, quarter turns and U-turns.
        # Keep diagonal estimates available by explicit selection for older courses.
        self.angle_mode = tk.StringVar(value="Grid only")
        self.quarter_ms = None  # optional manual override
        self._angle_cache = None
        self.angle_targets = []
        self._build_ui()
        self.refresh_ports()
        self.redraw_map()
        self.poll_job = self.root.after(40, self._poll_rx)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        # Top toolbar
        bar = ttk.Frame(self.root, padding=(8, 6))
        bar.pack(fill="x")

        ttk.Label(bar, text="Port:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=26, state="readonly")
        self.port_combo.pack(side="left", padx=(4, 4))

        ttk.Button(bar, text="Refresh", command=self.refresh_ports).pack(side="left", padx=(0, 6))

        ttk.Label(bar, text="Baud:").pack(side="left")
        self.baud_var = tk.StringVar(value="9600")
        baud_box = ttk.Combobox(
            bar, textvariable=self.baud_var, values=["9600", "115200", "57600"], width=8, state="readonly"
        )
        baud_box.pack(side="left", padx=(4, 6))

        self.dtr_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="DTR", variable=self.dtr_var).pack(side="left", padx=(0, 6))

        self.conn_btn = ttk.Button(bar, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=(0, 10))

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=4)

        ttk.Button(bar, text="? Status", command=lambda: self.send_cmd("?")).pack(side="left", padx=2)
        ttk.Button(bar, text="l Saved Log", command=lambda: self.send_cmd("l")).pack(side="left", padx=2)
        ttk.Button(bar, text="p Sensor", command=lambda: self.send_cmd("p")).pack(side="left", padx=2)
        self.telem_btn = ttk.Button(bar, text="t Stream", command=lambda: self.send_cmd("t"))
        self.telem_btn.pack(side="left", padx=2)
        if self.alt:
            ttk.Button(bar, text="v Route", command=lambda: self.send_cmd("v")).pack(side="left", padx=2)

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=6)

        # Put log/map controls on their own row so the last buttons stay
        # available at the minimum window size and with Windows DPI scaling.
        bar = ttk.Frame(self.root, padding=(8, 0, 8, 6))
        bar.pack(fill="x")
        ttk.Button(bar, text="Load Log", command=self.load_log_file).pack(side="left", padx=2)
        ttk.Button(bar, text="Paste Log", command=self.paste_log_dialog).pack(side="left", padx=2)
        ttk.Button(bar, text="Rotate 90°", command=self.rotate_map).pack(side="left", padx=2)
        ttk.Button(bar, text="Clear", command=self.clear_all).pack(side="left", padx=2)
        self.map_only = False
        self.map_only_btn = ttk.Button(bar, text="Map Only", command=self.toggle_map_only)
        self.map_only_btn.pack(side="left", padx=2)

        ttk.Separator(bar, orient="vertical").pack(side="left", fill="y", padx=8)
        self.run_var = tk.StringVar(value="Trial")
        selector = ttk.Combobox(bar, textvariable=self.run_var, width=10,
                                values=("Trial", "Replay"), state="readonly")
        selector.pack(side="left", padx=2)
        selector.bind("<<ComboboxSelected>>", self._select_run)
        self.play_btn = ttk.Button(bar, text="Play", width=7, command=self.toggle_play)
        self.play_btn.pack(side="left", padx=2)
        self.rate = tk.StringVar(value="1x")
        ttk.Combobox(bar, textvariable=self.rate, values=("0.5x","1x","2x","4x"),
                     state="readonly", width=5).pack(side="left", padx=2)
        self.show_labels = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="Distances", variable=self.show_labels,
                        command=self.redraw_map).pack(side="left", padx=6)

        mode = ttk.Combobox(bar, textvariable=self.angle_mode, values=ANGLE_MODES,
                            state="readonly", width=11)
        mode.pack(side="left", padx=2)
        mode.bind("<<ComboboxSelected>>", lambda _e: self._refresh_view())
        ttk.Button(bar, text="Edit angles", command=self.edit_angles).pack(side="left", padx=2)

        # Main split panes
        self.panes = ttk.PanedWindow(self.root, orient="horizontal")
        self.panes.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        # Left: Canvas + step timeline
        left_frame = ttk.Frame(self.panes)
        self.panes.add(left_frame, weight=5)

        self.canvas = tk.Canvas(left_frame, bg="#0f172a", highlightthickness=1, highlightbackground="#334155")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _e: self.redraw_map())
        self.canvas.bind("<Double-Button-1>", self._map_double_click)

        # Legend + timeline bar
        ctrl = ttk.Frame(left_frame, padding=(0, 6, 0, 0))
        ctrl.pack(fill="x")

        ttk.Button(ctrl, text="|<", width=3, command=lambda: self.jump_step(0)).pack(side="left")
        ttk.Button(ctrl, text="<", width=3, command=lambda: self.step_delta(-1)).pack(side="left", padx=2)
        ttk.Button(ctrl, text=">", width=3, command=lambda: self.step_delta(1)).pack(side="left")
        ttk.Button(ctrl, text=">| Live", command=self.go_live).pack(side="left", padx=(2, 8))

        self.step_label = ttk.Label(left_frame)
        self.step_label.pack(anchor="w", pady=(2, 0))
        self.step_scale = ttk.Scale(ctrl, from_=0, to=0, orient="horizontal", command=self._on_slider)
        self.step_scale.pack(side="left", fill="x", expand=True, padx=(8, 4))

        # Right: Sensors + Telemetry + Summary + Serial Monitor
        self.right_frame = ttk.Frame(self.panes, width=410)
        self.panes.add(self.right_frame, weight=1)

        # 8-Sensor Array Card
        legend = (f"ALT  |  {self.line_key}  (L -> R)" if self.alt
                  else "8-Channel IR Sensor View (Robot L -> R)")
        sens_box = ttk.LabelFrame(self.right_frame, text=legend, padding=8)
        sens_box.pack(fill="x", pady=(0, 6))

        self.sensor_canvas = tk.Canvas(sens_box, height=78, bg="#1e293b", highlightthickness=0)
        self.sensor_canvas.pack(fill="x")
        self.sensor_canvas.bind("<Configure>", lambda _e: self._draw_sensors())
        self.sensor_info = ttk.Label(sens_box, text="State: Idle  |  Error: 0  |  Leg: 0 cm  |  Motors: L=0 R=0")
        self.sensor_info.pack(anchor="w", pady=(5, 0))

        # Map / Diagnostics Summary Card
        diag_box = ttk.LabelFrame(self.right_frame, text="Arduino Brain & Anomaly Diagnostics", padding=8)
        diag_box.pack(fill="x", pady=(0, 6))

        self.summary_var = tk.StringVar(
            value="Nodes: 1  |  Resyncs: 0  |  LineSearches: 0\nRoute: (waiting for run)"
        )
        ttk.Label(diag_box, textvariable=self.summary_var, justify="left", wraplength=380).pack(anchor="w")

        # Serial Console
        log_box = ttk.LabelFrame(self.right_frame, text="Serial Log & Commands", padding=6)
        log_box.pack(fill="both", expand=True)

        self.log_text = scrolledtext.ScrolledText(
            log_box, width=44, height=16, bg="#0b1220", fg="#e2e8f0", insertbackground="#ffffff",
            font=("Consolas", 9), wrap="word", state="disabled"
        )
        self.log_text.pack(fill="both", expand=True)
        self.log_text.bind("<Key>", self._redirect_log_key)

        send_row = ttk.Frame(log_box, padding=(0, 5, 0, 0))
        send_row.pack(fill="x")
        ttk.Label(send_row, text="Command:").pack(side="left", padx=(0, 4))
        self.cmd_entry = ttk.Entry(send_row)
        self.cmd_entry.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.cmd_entry.bind("<Return>", lambda _e: self._send_entry())
        ttk.Button(send_row, text="Send", command=self._send_entry).pack(side="left", padx=(0, 4))
        self.tx_char_btn = ttk.Button(send_row, text="TX:FFE1", width=8, command=self.toggle_ble_tx)
        self.tx_char_btn.pack(side="left", padx=(0, 4))
        ttk.Button(send_row, text="Save .txt", command=self.save_log).pack(side="left")

        self._draw_sensors()

    # ----- Serial / COM actions -----
    def refresh_ports(self):
        ports = list_serial_ports()
        self._port_map = {disp: com for com, disp in ports}
        values = [disp for _, disp in ports]
        self.port_combo["values"] = values
        if values and not self.port_var.get():
            self.port_var.set(values[0])
        elif not values:
            self.port_var.set("(No COM ports found)")

    def toggle_connect(self):
        if self.serial.is_open:
            self.disconnect()
            return
        disp = self.port_var.get()
        com = self._port_map.get(disp)
        if not com:
            messagebox.showwarning("No Port", "Select a valid USB, Bluetooth, or BLE port first.")
            return
        try:
            baud = int(self.baud_var.get())
            if com.startswith("BLE:"):
                self.serial = BleSerial()
            else:
                self.serial = WinSerial()
            self.serial.open(com, baud=baud, dtr=self.dtr_var.get())
        except Exception as exc:
            messagebox.showerror("Connection Failed", str(exc))
            return

        self.conn_btn.config(text="Disconnect")
        if com.startswith("BLE:"):
            self.tx_char_btn.config(text=f"TX:{self.serial.tx_uuid:04X}")
            self._append_log(f"[PC] Connecting over BLE GATT (0xFFE0) to {disp}...\n")
        else:
            self._append_log(f"[PC] Connected to {com} @ {baud} baud\n")
        self.rx_stop.clear()
        self.rx_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.rx_thread.start()

    def disconnect(self):
        self.rx_stop.set()
        self.serial.close()
        self.conn_btn.config(text="Connect")
        self._append_log("[PC] Disconnected\n")

    def _reader_loop(self):
        buf = b""
        port = self.serial
        while not self.rx_stop.is_set() and port is self.serial and port.is_open:
            try:
                chunk = port.read_chunk(512)
            except OSError as exc:
                if self.rx_stop.is_set() or port is not self.serial:
                    break
                self.rx_queue.put(("ERR", str(exc)))
                break
            if self.rx_stop.is_set() or port is not self.serial:
                break
            if not chunk:
                # A BLE notification may contain only part of a line. Never
                # flush a plausible-looking truncated distance on a timeout.
                continue
            if len(buf) > 4096:
                self.rx_queue.put(("LINE", "[PC] Incomplete serial record dropped"))
                buf = b""
            buf += chunk
            while b"\n" in buf:
                raw_line, buf = buf.split(b"\n", 1)
                line = raw_line.decode("utf-8", errors="replace").strip("\r\n ")
                if line:
                    self.rx_queue.put(("LINE", line))

    def toggle_map_only(self):
        self.map_only = not self.map_only
        if self.map_only:
            self.panes.forget(self.right_frame)
            self.map_only_btn.config(text="Show Panel")
        else:
            self.panes.add(self.right_frame, weight=1)
            self.map_only_btn.config(text="Map Only")
        self.redraw_map()

    def toggle_ble_tx(self):
        if not isinstance(self.serial, BleSerial) or not self.serial.is_open:
            self._append_log("[PC] Connect BLE first to switch TX characteristic.\n")
            return
        new_u = self.serial.cycle_tx_char()
        self.tx_char_btn.config(text=f"TX:{new_u:04X}")
        self._append_log(f"[PC] BLE TX characteristic set to 0x{new_u:04X}\n")

    def _poll_rx(self):
        updated = False
        for _ in range(100):
            try:
                kind, payload = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "ERR":
                self._append_log(f"[PC ERROR] {payload}\n")
                self.disconnect()
                break
            self._handle_line(payload)
            updated = True
        if updated:
            self.redraw_map()
            self._draw_sensors()
            self._update_summary()
        self.poll_job = self.root.after(40, self._poll_rx)

    def send_cmd(self, ch: str):
        if not self.serial.is_open:
            self._append_log(f"[PC] Not connected (cannot send '{ch}')\n")
            return
        try:
            if isinstance(self.serial, BleSerial):
                self._append_log(f"[TX 0x{self.serial.tx_uuid:04X}] {ch}\n")
            else:
                self._append_log(f"[TX] {ch}\n")
            self.serial.write(ch.encode("ascii"))
        except OSError as exc:
            self._append_log(f"[PC Write Error] {exc}\n")

    def _send_entry(self):
        txt = self.cmd_entry.get().strip()
        if txt:
            self.send_cmd(txt)
            self.cmd_entry.delete(0, "end")

    # ----- Parsing -----
    def _redirect_log_key(self, event):
        # Allow Ctrl+C / selection inside log_text; route typed commands straight to Command entry.
        if (event.state & 0x4) or not event.char or not event.char.isprintable():
            return
        self.cmd_entry.focus_set()
        self.cmd_entry.insert("end", event.char)
        return "break"

    def _append_log(self, text: str):
        self.session_log.append(text)
        self.log_text.config(state="normal")
        self.log_text.insert("end", text)
        self.log_text.see("end")
        self.log_text.config(state="disabled")

    def _reset_readings(self, state=0):
        self.live_state = state
        self.live_telem_on = False
        self.live_mask = self.live_err = self.live_cm = 0
        self.live_l = self.live_r = 0

    def _start_replay(self, missing_header=False):
        self._reset_readings()
        if len(self.trial.frames) > 1 and not self.trial.finished:
            self.trial.partial = True
        self.replay = self.tracker = MazeTracker(replay=True)
        self.replay.new_drive = self.trial.new_drive
        self.replay.expected = self.trial.expected
        self.replay.plan = self.trial.plan
        self.replay.reference = tuple(zip(self.trial.route_lengths, self.trial.route_seq))
        self.replay.missing_header = self.replay.partial = missing_header
        self.go_live()

    def _reconcile(self):
        replay = self.replay
        if not replay or not replay.duration:
            return
        if replay.plan:
            replay = replay.indexed_map()
        observed = tuple(zip(replay.route_lengths, replay.route_seq))
        self.trial = self.trial.repair_return(replay.plan[0] if replay.plan else observed)
        if not replay.indexed:
            replay = replay.repair_legacy(self.trial)
        replay.align_partial_trial(self.trial)
        self.tracker = self.replay = replay
        self._sync_slider()

    def _handle_line(self, line: str):
        # Legacy and indexed replay packets share their first six fields.
        if line.startswith("@"):
            # Retain full packets in the export without flooding the console.
            self.session_log.append(line + "\n")
            match = re.fullmatch(r"@(\d{1,2}),(\d{1,3}),(-?\d{1,3}),(-?\d{1,3}),(-?\d{1,3}),(\d{1,3})(?:,(\d{1,3}))?", line)
            if match:
                values = tuple(map(int, match.groups()[:6]))
                index = int(match[7]) if match[7] is not None else None
                st, mask, err, left, right, cm = values
                if (st in STATE_NAMES and mask <= 255 and abs(err) <= 112 and
                        max(abs(left), abs(right)) <= 255 and cm <= 256 and
                        (index is None or index <= 192)):
                    if ((index is not None and (not self.tracker.replay or self.tracker.ended))
                            or (self.tracker.ended and self.tracker.duration and st == 3)):
                        self._start_replay(missing_header=True)
                    elif (self.tracker.new_drive and self.tracker.ended and not self.tracker.finished
                          and index is None and st == 3):
                        # Test 4 lost a dry-run header after a timeout. Never
                        # join a restart to the map from the failed attempt.
                        self.trial = self.tracker = MazeTracker()
                        self.trial.new_drive = True
                        self.trial.missing_header = self.trial.partial = self.trial.start_unknown = True
                        self.replay = None
                        self.go_live()
                    t = self.tracker
                    # A BLE capture may start mid-trial (Test 11). Only ALT uses
                    # these equal/opposite pivot duties, distinct from 170/220.
                    if (self.alt and not t.profile_known and st == 5 and
                            left == -right and abs(left) in (150, 172, 180, 195, 230, 235)):
                        t.new_drive = t.profile_known = True
                        t.missing_header = t.partial = True
                    self.live_state, self.live_mask, self.live_err, self.live_l, self.live_r, self.live_cm = values
                    self.live_telem_on = True
                    self.tracker.sample(values, index)
                    self._sync_slider()
                    return
            self.tracker.bad_packets += 1
            return

        self._append_log(line + "\n")

        if line.startswith(("ALT black tape", "ALT white line")) and not self.tracker.started:
            # Earlier ALT builds shared the same colour banner for both motors.
            self.tracker.new_drive = self.tracker.profile_known = "[ALT-1000]" in line
        if line.startswith("Saved run log (0 events)"):
            return
        if line.startswith(("Run: dry from START", "Run: checkpoint", "Saved run log (")):
            self._reset_readings()
            self.trial = self.tracker = MazeTracker()
            self.trial.new_drive = "[ALT-1000]" in line
            self.trial.profile_known = True
            self.trial.started = not line.startswith("Saved run log")
            self.trial.start_unknown = self.trial.partial = line.startswith("Run: checkpoint")
            if not line.startswith("Saved run log"):
                self.replay = None
            self.go_live()
            return

        if line.startswith("Run: replay"):
            self._start_replay()
            self.replay.new_drive = "[ALT-1000]" in line
            self.replay.profile_known = True
            return

        if line.startswith("Plan "):
            plan = decode_plan(line)
            t = self.tracker
            if plan is None or (t.expected is not None and len(plan[0]) != t.expected):
                t.bad_packets += 1
                return
            t.plan, t.expected = plan, len(plan[0])
            if t.replay:
                self._reconcile()
            else:
                self.trial = self.tracker = t.repair_return(plan[0])
                self._sync_slider()
            return

        if line == "Telemetry OFF":
            self._reset_readings()
            return

        saved = re.fullmatch(r"MAIN: saved route, decisions=(\d+)", line)
        if saved:
            self.trial.expected = int(saved[1])
            return

        timing = re.fullmatch(r"(Replay|Dry attempt) ms: (\d+)", line)
        if timing:
            self._reset_readings(9)
            if (timing[1] == "Replay") == self.tracker.replay:
                self.tracker.duration = int(timing[2])
                if self.tracker.replay:
                    self.tracker.finish_replay()
                    self._reconcile()
                elif not self.tracker.finished:
                    self.tracker.partial = True
                self.tracker.ended = True
                self._sync_slider()
            return

        m_j = re.match(r"^J\s+cm=(\d+)\s+exits=(\d+)\s+move=(\d+)", line)
        if m_j:
            cm, exits_rel, move = int(m_j.group(1)), int(m_j.group(2)), int(m_j.group(3))
            if cm > 256 or exits_rel > 15 or move not in TURN_NAMES:
                self.tracker.bad_packets += 1
                return
            t = self.tracker
            if t.pending_return:
                t.pending_return = False
                incoming = (t.heading + 2) & 3
                ports = (1 << t.heading) | sum(1 << ((incoming+d) & 3)
                                              for d in (0,1,3) if exits_rel & (1 << d))
                if ports == t.nodes[t.current]["exits"] and t.nodes[t.current]["next"][t.heading] is None:
                    t.on_junction(cm, 0, 2, True)
            t.on_junction(cm, exits_rel, move)
            self.live_cm = 0
            self._sync_slider()
            return

        m_p = re.match(r"^P\s+(?:turn=(\d+)\s+)?ms=(\d+)", line)
        if m_p:
            t = self.tracker
            ms = int(m_p[2])
            turn = int(m_p[1]) if m_p[1] else t.last_move
            # Test 12 connected after the run header and has no @ frames.
            # Only infer from a completed turn matched to its own J, inside
            # the fast profile and below the old firmware's lock minimum.
            if (self.alt and not t.profile_known and not t.replay
                    and turn in (1, 2, 3) and t.last_move == turn
                    and "junction" in t.snapshots[-1] and "pivot_ms" not in t.snapshots[-1]
                    and (350 if turn == 2 else 150) <= ms < t.pivot_range(turn)[0]):
                t.new_drive = t.profile_known = True
                t.missing_header = t.partial = t.start_unknown = True
            t.on_pivot(ms, turn)
            self.tracker.spin_changed = False
            return

        goal = re.match(r"^G\s+cm=(\d+)", line)
        if goal:
            self._reset_readings(9)
            if int(goal[1]) > 256:
                self.tracker.bad_packets += 1
                return
            self.tracker.on_finish(int(goal[1]))
            self._sync_slider()
            return

        m_ls = re.match(r"^LineSearch\s+dir=([+-])\s+err=(\d+)\s+cm=(\d+)", line)
        if m_ls:
            self.tracker.search_count += 1
            self.tracker.mark_on_current_leg(
                int(m_ls.group(3)), "WARN", f"LineSearch {m_ls.group(1)} err={m_ls.group(2)}"
            )
            return

        if "Map resynchronised" in line or line.startswith("Resync "):
            self.tracker.partial = True
            self.tracker.resync_count += 1
            # The Nano reports R immediately before the J that caused it.
            self.tracker.pending_resync = True
            return

        m_stop = re.match(r"^Stop\s+code=(\d+)\s+cm=(\d+)", line)
        if m_stop:
            self.tracker.mark_on_current_leg(
                int(m_stop.group(2)), "FAULT", f"Stop code={m_stop.group(1)}"
            )
            self.tracker.ended = True
            self._reset_readings(10)
            return

        if line.startswith((
                "Boot after interrupted run",
                "Turn timeout",
                "Junction still covered",
                "Stored exit missing",
                "Unexpected junction",
                "Finish before end of route",
                "Map lost after finish",
                "No route storage",
                "No valid saved route",
                "Line lost off side",
                "Start line lost",
                "Back-off timeout",
                "Stopped by button",
        )):
            self.tracker.ended = True
            # Keep the new ALT correction timeout and last sensor mask on the map.
            lost = re.fullmatch(r"Line lost off side (probe|follow) ms=(\d+) mask=(\d+)", line)
            label = (f"{lost[1].capitalize()} lost {lost[2]}ms mask={lost[3]}"
                     if lost else line[:28])
            if self.tracker.new_drive:
                # Keep the sensor mask visible on the ALT map, even for
                # a turn timeout with a longer serial diagnostic.
                pivot = re.match(r"Turn timeout move=([123]) ms=(\d+) mask=(\d+)", line)
                if pivot:
                    label = f"{TURN_SHORT[int(pivot[1])]} timeout {pivot[2]}ms mask={pivot[3]}"
                elif line.startswith("Junction still covered"):
                    label = line.replace(" mask=", " / ")
            self.tracker.mark_on_current_leg(self.live_cm, "FAULT", label)
            self._reset_readings(10)
            return

        if line.startswith("Mapped route") or line.startswith("Travelled route"):
            self._reset_readings(9)
            if not self.tracker.finished:
                self.tracker.partial = True
            self._sync_slider()
            return

        m_line = re.match(r"^Line L->R\s+([01]{8})\s+error\s+(-?\d+)", line)
        if m_line:
            bits = m_line.group(1)
            mask = 0
            for idx, ch in enumerate(bits):
                if ch == "1":
                    mask |= 1 << idx
            self.live_mask = mask
            self.live_err = int(m_line.group(2))
            return

    def viewed(self):
        if self.run_var.get() == "Replay" and self.replay is not None:
            return self.replay
        return self.trial

    def _select_run(self, event=None):
        self._pause()
        if self.replay is None:
            self.run_var.set("Trial")
        self.follow_live = self.viewed() is self.tracker
        self.view_step = len(self.viewed().frames)-1
        self._sync_slider()
        self._refresh_view()

    def _sync_slider(self):
        if self.loading:
            return
        max_idx = len(self.viewed().frames)-1
        self.step_scale.configure(to=max_idx)
        if self.follow_live:
            self.view_step = max_idx
        self.step_scale.set(self.view_step)

    # ----- Offline log tools -----
    def load_log_file(self):
        path = filedialog.askopenfilename(
            title="Select Serial / Saved Run Log", filetypes=[("Text files", "*.txt *.log"), ("All files", "*.*")]
        )
        if not path:
            return
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            self.load_log_text(fh.read(), source_name=os.path.basename(path))

    def paste_log_dialog(self):
        win = tk.Toplevel(self.root)
        win.title("Paste Serial Monitor / 'l' Run Log")
        win.geometry("620x420")
        txt = scrolledtext.ScrolledText(win, font=("Consolas", 9))
        txt.pack(fill="both", expand=True, padx=8, pady=8)

        def apply_paste():
            self.load_log_text(txt.get("1.0", "end"), source_name="Pasted Log")
            win.destroy()

        ttk.Button(win, text="Visualize This Log", command=apply_paste).pack(pady=(0, 8))

    def load_log_text(self, content: str, source_name: str = "Log"):
        self.quarter_ms = None
        self.clear_all()
        self._append_log(f"[PC] Loaded {source_name}\n")
        self.loading = True
        notes = []
        try:
            for raw in content.splitlines():
                line = raw.strip().lstrip("\ufeff")
                if line.startswith(("[PC] TrackAngles ", "[PC] VisitAngle ")):
                    notes.append(line)
                elif line:
                    self._handle_line(line)
            self.restore_angles(notes)
            # File imports can end mid-pivot without a stop or finish message.
            if (self.tracker.have_samples or self.tracker.started) and not self.tracker.ended and not self.tracker.finished:
                self.tracker.partial = True
        finally:
            self.loading = False
        self.go_live()

    def save_log(self):
        path = filedialog.asksaveasfilename(
            defaultextension=".txt", filetypes=[("Text file", "*.txt")], title="Save Serial Log"
        )
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                if self.alt:
                    fh.write(f"[PC] ALT display | {self.line_key}\n")
                fh.writelines(self.session_log)
                fh.writelines(self.angle_notes())

    def clear_all(self):
        self._pause()
        self._angle_cache = None
        self.trial = self.tracker = MazeTracker()
        self.replay = None
        self.run_var.set("Trial")
        self.follow_live = True
        self._reset_readings()
        self.session_log.clear()
        self.log_text.config(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.config(state="disabled")
        self._sync_slider()
        self.redraw_map()
        self._draw_sensors()
        self._update_summary()

    # ----- Timeline & Map Drawing -----
    def pivot_reference(self, t):
        if self.quarter_ms is not None:
            return self.quarter_ms
        if not t.new_drive:
            return 700
        # Replay samples only every 80 ms. Reuse the median of likely
        # right-angle locks in the paired trial when available.
        trial = self.trial if t.replay else t
        if trial.new_drive:
            drift = trial.drift_visits()
            # Repeated two-arm turns provide a reference even when they
            # finish below 255 ms. Single-arm corners may be diagonals.
            crosses = sorted(s["pivot_ms"] for i, s in enumerate(trial.snapshots)
                             if i not in drift and 190 <= s.get("pivot_ms", 0) <= 625
                             and s.get("junction", (0, 0))[1] & 10 == 10
                             and s["junction"][2] in (1, 3))
            if len(crosses) >= 2 and crosses[len(crosses)//2] < 255:
                return crosses[len(crosses)//2]
            times = sorted(s["pivot_ms"] for i, s in enumerate(trial.snapshots)
                           if i not in drift and 255 <= s.get("pivot_ms", 0) <= 585
                           and s.get("junction", (0, 0, 0))[2] in (1, 3))
            if len(times) >= 3:
                return times[len(times)//2]
            # Use a completed two-arm T for the first few turns. A slow
            # 471 ms T is a poor match for the unloaded 340 ms default.
            for s in trial.snapshots:
                if (s.get("junction", (0,0,0))[1] & 10 == 10 and s["junction"][2] in (1,3)
                        and 300 <= s.get("pivot_ms", 0) <= 625):
                    return s["pivot_ms"]
        return 340

    def angle_trace(self):
        t = self.viewed()
        auto = self.angle_mode.get() == "Auto angles"
        reference = self.pivot_reference(t)
        key = (t, t.new_drive, len(t.frames), t.snapshots[-1].get("pivot_ms"), reference, auto)
        if self._angle_cache is None or self._angle_cache[0] != key:
            self._angle_cache = key, AngleTrace(t, reference, auto)
        return self._angle_cache[1]

    def displayed_trace(self):
        if self.angle_mode.get() == "Grid only":
            return None
        trace = self.angle_trace()
        return trace if not trace.auto or trace.mixed else None

    def edit_angles(self, step=None):
        self._pause()
        if self.angle_mode.get() == "Grid only":
            self.angle_mode.set("Auto angles")
        self._refresh_view()
        t = self.viewed()
        win = tk.Toplevel(self.root)
        win.title("Track angles - " + self.run_var.get())
        win.transient(self.root)
        body = ttk.Frame(win, padding=14)
        body.pack(fill="both", expand=True)
        body.columnconfigure(1, weight=1)
        selected = tk.StringVar(value=str(step or max(1, self._frame()[0])))
        preview = tk.StringVar()
        error = tk.StringVar()
        fields = [tk.StringVar() for _ in range(4)]
        degree, bends, join, reference = fields
        reference.set(str(self.pivot_reference(t)))
        last = len(t.snapshots)-1
        ttk.Label(body, text="Visit number").grid(row=0, column=0, sticky="w")
        choice = ttk.Combobox(body, width=12, textvariable=selected, state="readonly",
                              values=list(range(1,last+1)))
        choice.grid(row=0, column=1, sticky="w", padx=10)
        ttk.Label(body, textvariable=preview, foreground="#0369a1").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=8)
        rows = [
            ("Turn at this visit", "Degrees from incoming direction. Left is negative, right positive."),
            ("Bends before this visit", "Distance in cm from the previous visit and turn in degrees.\n"
             "Example 12:30, 25:-40. Enter none to ignore automatic bends."),
            ("Join earlier visit", "Enter its number, 0 for START, or -1 to prevent automatic joining."),
            ("90-degree pivot (ms)", "ALT-1000 estimates from trial pivots. Clear this field to restore automatic timing."),
        ]
        entries = []
        for i, (field, (label, hint)) in enumerate(zip(fields, rows)):
            row = 2+i*2
            ttk.Label(body, text=label).grid(row=row, column=0, sticky="w")
            entry = ttk.Entry(body, textvariable=field, width=32)
            entry.grid(row=row, column=1, padx=10, sticky="ew")
            entries.append(entry)
            ttk.Label(body, text=hint, foreground="#475569", wraplength=475).grid(
                row=row+1, column=0, columnspan=2, sticky="w", pady=(2,10))
        ttk.Label(body, text="Blank fields use estimates. These edits only affect the displayed map.").grid(
            row=10, column=0, columnspan=2, sticky="w")
        ttk.Label(body, textvariable=error, foreground="#b91c1c", wraplength=475).grid(
            row=11, column=0, columnspan=2, sticky="w", pady=4)

        def populate(event=None):
            error.set("")
            if not last:
                preview.set("Load a log or wait for the first junction to edit a visit.")
                for entry in entries[:3]:
                    entry.config(state="disabled")
                return
            i = int(selected.get())
            a = self.angle_trace()
            length = a.paths[i][-1][0]
            preview.set(f"Incoming leg {length:g} cm    /    {a.label(i)}")
            values = t.angle_edits.get(i, (None,None,None))
            for field, value in zip(fields, format_angle_edit(values)):
                field.set(value)
            goal = "goal_cm" in t.snapshots[i]
            for entry in (entries[0], entries[2]):
                entry.config(state="disabled" if goal else "normal")

        def apply():
            if t is not self.viewed():
                error.set("Run changed. Close this window and reopen the editor.")
                return
            try:
                ms = int(reference.get()) if reference.get().strip() else None
                if ms is not None and not 100 <= ms <= 3000:
                    raise ValueError("Enter a pivot time from 100 to 3000 ms.")
                if last:
                    i = int(selected.get())
                    values = angle_edit(i, self.angle_trace().paths[i][-1][0],
                                        degree.get().strip(), bends.get().strip(), join.get().strip())
                    if values == (None,None,None):
                        t.angle_edits.pop(i, None)
                    else:
                        t.angle_edits[i] = values
            except ValueError as exc:
                error.set(str(exc))
                return
            if ms != self.pivot_reference(t):
                self.quarter_ms = ms
            self._angle_cache = None
            self._refresh_view()
            populate()
            error.set("")

        choice.bind("<<ComboboxSelected>>", populate)
        buttons = ttk.Frame(body)
        buttons.grid(row=12, column=0, columnspan=2, sticky="e")
        ttk.Button(buttons, text="Apply", command=apply).pack(side="left", padx=4)
        ttk.Button(buttons, text="Close", command=win.destroy).pack(side="left")
        populate()

    def _map_double_click(self, event):
        for i, x, y in reversed(self.angle_targets):
            if i and math.hypot(x-event.x, y-event.y) <= 16:
                self.edit_angles(i)
                return

    def angle_notes(self):
        if self.angle_mode.get() != "Auto angles" or self.quarter_ms is not None or any(
                t and t.angle_edits for t in (self.trial, self.replay)):
            yield f"[PC] TrackAngles {ANGLE_MODES.index(self.angle_mode.get())} {self.quarter_ms or 0:03d}\n"
            for name, t in (("Trial", self.trial), ("Replay", self.replay)):
                if t:
                    for i, values in sorted(t.angle_edits.items()):
                        yield f"[PC] VisitAngle {name} {i} " + "|".join(format_angle_edit(values)) + "\n"

    def restore_angles(self, notes):
        # These PC-only lines are never sent to the robot. Read them after
        # reconciling all missing steps so the visit numbers are stable.
        for line in notes:
            config = re.fullmatch(r"\[PC\] TrackAngles ([012]) (\d{3,4})", line)
            if config and (config[2] == "000" or 100 <= int(config[2]) <= 3000):
                # A saved practice log must not silently re-enable diagonal turns.
                if self.angle_mode.get() != "Grid only":
                    self.angle_mode.set(ANGLE_MODES[int(config[1])])
                self.quarter_ms = int(config[2]) or None
                continue
            edit = re.fullmatch(r"\[PC\] VisitAngle (Trial|Replay) (\d{1,5}) (.*)", line)
            if edit:
                t = self.trial if edit[1] == "Trial" else self.replay
                i, parts = int(edit[2]), edit[3].split("|")
                if t and 0 < i < len(t.snapshots) and len(parts) == 3:
                    snap = t.snapshots[i]
                    length = snap.get("junction", (snap.get("goal_cm", 0),))[0]
                    try:
                        t.angle_edits[i] = angle_edit(i, length, *parts)
                    except ValueError:
                        continue
        self._angle_cache = None

    def rotate_map(self):
        self.rot_quads = (self.rot_quads + 1) % 4
        self.redraw_map()

    def _refresh_view(self):
        self.redraw_map()
        self._draw_sensors()
        self._update_summary()

    def _pause(self):
        if self.play_job is not None:
            self.root.after_cancel(self.play_job)
            self.play_job = None
        self.play_btn.config(text="Play")

    def toggle_play(self):
        if self.play_job is not None:
            self._pause()
            return
        t = self.viewed()
        if len(t.frames) < 2:
            return
        self.follow_live = False
        if self.view_step >= len(t.frames)-1:
            self.view_step = 0
        self.play_btn.config(text="Pause")
        self._play_frame()

    def _play_frame(self):
        self.play_job = None
        t = self.viewed()
        self._sync_slider()
        self._refresh_view()
        if self.view_step >= len(t.frames)-1:
            self._pause()
            return
        delay = 80 if t.frames[self.view_step][1] else (1 if t.have_samples else 550)
        def advance():
            self.view_step += 1
            self._play_frame()
        self.play_job = self.root.after(max(1, round(delay/float(self.rate.get()[:-1]))), advance)

    def jump_step(self, idx: int):
        self._pause()
        self.follow_live = False
        self.view_step = max(0, min(len(self.viewed().frames)-1, idx))
        self._sync_slider()
        self._refresh_view()

    def step_delta(self, d: int):
        # Arrow buttons skip to decisions. The slider accesses every packet.
        frames = self.viewed().frames
        i = self.view_step
        target = frames[i][0] + d
        while 0 <= i+d < len(frames) and frames[i][0] != target:
            i += d
        while i > 0 and frames[i-1][0] == target:
            i -= 1
        self.jump_step(i)

    def go_live(self):
        self._pause()
        self.run_var.set("Replay" if self.tracker.replay else "Trial")
        self.follow_live = True
        if not self.loading:
            self._sync_slider()
            self._refresh_view()

    def _on_slider(self, val):
        idx = int(float(val) + 0.5)
        if idx != self.view_step:
            self.jump_step(idx)

    def _frame(self):
        t = self.viewed()
        return t.frames[min(self.view_step, len(t.frames)-1)]

    def _rot(self, x: float, y: float):
        for _ in range((self.rot_quads + self.viewed().orientation_offset) % 4):
            x, y = -y, x
        return x, y

    def redraw_map(self):
        c = self.canvas
        c.delete("all")
        w = max(200, c.winfo_width())
        h = max(200, c.winfo_height())

        t = self.viewed()
        snaps = t.snapshots
        idx, packet, offset = self._frame()
        snap = snaps[idx]
        self.angle_targets = []
        angles = self.displayed_trace()
        label = snap["label"]
        if not angles and self.angle_mode.get() == "Auto angles" and "junction" in snap:
            trace = self.angle_trace()
            if abs(trace.turns[idx]) == 90:
                label += "   ~90\N{DEGREE SIGN}" if trace.sources[idx] != "90 deg assumed" else "   (90 deg assumed)"
        if self.angle_mode.get() == "Grid only" and "junction" in snap:
            label += ("", "   90 deg right", "   180 deg", "   90 deg left")[snap["junction"][2]]
        if angles:
            label = angles.label(idx)
            if idx and "junction" in snap:
                cm, exits, move, inferred = snap["junction"]
                label = f"{cm} cm   {TURN_SHORT[move]}   {label}"
            nodes, edges = [], []
            for i, p in enumerate(angles.points[:idx+1]):
                nodes.append(dict(id=i, x=p.real, y=p.imag, goal="goal_cm" in snaps[i],
                                  visits=1, exits=0))
                if i:
                    path = angles.paths[i]
                    inferred = snaps[i].get("junction", (0,0,0,False))[3]
                    edges.append(dict(u=i-1, v=i, path=path, cm=path[-1][0],
                                      count=1, estimated=(inferred or i in angles.drift)
                                      and not t.replay))
            for i, target in angles.links.items():
                if i <= idx:
                    nodes[target]["visits"] += 1
            markers = []
            for m in snap["markers"]:
                trace, _ = angles.pose(m["step"], m["offset"])
                markers.append(dict(m, x=trace[-1].real, y=trace[-1].imag))
            track, hd = angles.pose(idx, offset)
            rx, ry = track[-1].real, track[-1].imag
            unit = direction(hd)
            ux, uy = unit.real, unit.imag
            pts = [self._rot(p.real, p.imag) for path in angles.paths for _,p in path]
            pts += [self._rot(p.real, p.imag) for p in track] + [(0,0)]
        else:
            nodes = snap["nodes"]
            edges = snap["edges"]
            # Loop fitting can move a junction after its first visit.
            markers = [dict(m, x=nodes[m["node"]]["x"], y=nodes[m["node"]]["y"])
                       if 0 <= m.get("node", -1) < len(nodes) else m for m in snap["markers"]]
            cur = nodes[snap["current"]]
            hd = snap["heading"]
            ux, uy = DX[hd], DY[hd]
            rx, ry = cur["x"] + ux*offset, cur["y"] + uy*offset
            track = [complex(cur["x"],cur["y"]), complex(rx,ry)]
            pts = [self._rot(n["x"], n["y"]) for n in snaps[-1]["nodes"]]
            pts.append(self._rot(rx, ry))
        self.step_label.config(text=f"Step {idx}/{len(snaps)-1}   {label}   |   Frame {self.view_step+1}/{len(t.frames)}")
        pts += [self._rot(m["x"], m["y"]) for m in markers]
        xs = [p[0] for p in pts] or [0]
        ys = [p[1] for p in pts] or [0]
        min_x, max_x = min(xs) - 25, max(xs) + 25
        min_y, max_y = min(ys) - 25, max(ys) + 25
        span_x = max(80.0, max_x - min_x)
        span_y = max(80.0, max_y - min_y)
        scale = min((w - 50) / span_x, (h - 50) / span_y)
        cx_mid = (min_x + max_x) / 2.0
        cy_mid = (min_y + max_y) / 2.0

        def to_px(wx, wy):
            rx, ry = self._rot(wx, wy)
            return w / 2.0 + (rx - cx_mid) * scale, h / 2.0 + (ry - cy_mid) * scale

        # Background 20 cm grid
        gx0 = int(math.floor(min_x / 20.0) * 20)
        gx1 = int(math.ceil(max_x / 20.0) * 20)
        gy0 = int(math.floor(min_y / 20.0) * 20)
        gy1 = int(math.ceil(max_y / 20.0) * 20)
        for gx in range(gx0, gx1 + 1, 20):
            px = w / 2.0 + (gx - cx_mid) * scale
            c.create_line(px, 0, px, h, fill="#1e293b")
        for gy in range(gy0, gy1 + 1, 20):
            py = h / 2.0 + (gy - cy_mid) * scale
            c.create_line(0, py, w, py, fill="#1e293b")

        # Unexplored frontier stubs (yellow dashed)
        for n in nodes:
            x0, y0 = to_px(n["x"], n["y"])
            for d in range(4):
                if (n["exits"] & (1 << d)) and n["next"][d] is None:
                    sx, sy = to_px(n["x"] + DX[d] * 12, n["y"] + DY[d] * 12)
                    c.create_line(x0, y0, sx, sy, fill="#facc15", width=2, dash=(4, 3))
                    c.create_oval(sx - 3, sy - 3, sx + 3, sy + 3, fill="#facc15", outline="")

        labels = []
        # Explored edges
        for e in edges:
            u, v = nodes[e["u"]], nodes[e["v"]]
            x1, y1 = to_px(u["x"], u["y"])
            x2, y2 = to_px(v["x"], v["y"])
            col = "#38bdf8" if e["count"] == 1 else "#a78bfa"
            wid = 4 if e["count"] == 1 else 5
            if e.get("estimated"):
                col = "#fb923c"
            if angles:
                points = [to_px(p.real, p.imag) for _, p in e["path"]]
                if e["v"] in angles.links:
                    col = "#a78bfa"
                c.create_line(*points, fill=col, width=wid, capstyle="round", joinstyle="round")
                for j, (bx, by) in enumerate(points[1:-1], 1):
                    c.create_oval(bx-3, by-3, bx+3, by+3, fill="#fbbf24", outline="")
                    if self.show_labels.get():
                        p, q, r = (s[1] for s in e["path"][j-1:j+2])
                        yaw = abs(math.degrees(cmath.phase((r-q)*(q-p).conjugate())))
                        c.create_text(bx+6, by-9, text=f"~{yaw:.0f}\N{DEGREE SIGN}", anchor="w",
                                      tags="label", fill="#fbbf24", font=("Segoe UI", 8))
                (x1,y1), (x2,y2) = max(zip(points, points[1:]), key=lambda pair: math.dist(*pair))
            else:
                c.create_line(x1, y1, x2, y2, fill=col, width=wid, capstyle="round")
            mx, my = (x1 + x2) / 2, (y1 + y2) / 2
            if self.show_labels.get():
                label = ("~" if t.replay or e.get("estimated") else "") + str(e["cm"]) + " cm"
                if e["count"] > 1:
                    label += f" x{e['count']}"
                labels.append((mx, my, label, abs(x1-x2) < abs(y1-y2), e.get("estimated", False)))

        # Nodes
        for n in nodes:
            px, py = to_px(n["x"], n["y"])
            if angles:
                self.angle_targets.append((n["id"], px, py))
                if n["id"] in angles.links:
                    continue
            if angles and n["id"] in angles.drift:
                c.create_oval(px-3, py-3, px+3, py+3, fill="#fb923c", outline="")
                continue
            if n["id"] == 0:
                fill, tag = "#22c55e", "ORIGIN" if t.start_unknown else "START"
            elif n["goal"]:
                fill, tag = "#ef4444", "END"
            else:
                fill, tag = ("#f97316" if n["visits"] > 1 else "#e2e8f0"), f"#{n['id']}"
            if angles and not n["goal"]:
                returns = [str(i) for i,k in angles.links.items() if k == n["id"] and i <= idx]
                if returns:
                    tag += "/" + "/".join(returns)
                elif n["id"] and abs(angles.turns[n["id"]]) not in (0, 180):
                    exact = angles.sources[n["id"]] == "manual"
                    tag += (" " if exact else " ~") + f"{abs(angles.turns[n['id']]):.0f}\N{DEGREE SIGN}"
            r = 8 if n["id"] == 0 or n["goal"] else 6
            c.create_oval(px - r, py - r, px + r, py + r, fill=fill, outline="#0f172a", width=2)
            for ox, oy in ((10,-12),(-10,-12),(10,12),(-10,12)):
                item = c.create_text(px+ox, py+oy, text=tag, fill=fill,
                                     font=("Segoe UI", 8, "bold"), anchor="w" if ox>0 else "e")
                if not any("label" in c.gettags(i) for i in c.find_overlapping(*c.bbox(item))):
                    c.addtag_withtag("label", item)
                    break
                c.delete(item)

        # Put dimensions beside corridors, skipping crowded labels at small zoom.
        for mx, my, label, vertical, estimated in sorted(labels, key=lambda x: not x[-1]):
            for sign in (1, -1, 2, -2):
                dx, dy = (10*sign, 0) if vertical else (0, 12*sign)
                anchor = ("w" if sign > 0 else "e") if vertical else "center"
                item = c.create_text(mx+dx, my+dy, text=label, anchor=anchor,
                                     fill="#fb923c" if estimated else "#cbd5e1", font=("Segoe UI", 8))
                x0, y0, x1, y1 = c.bbox(item)
                if (x0 >= 2 and x1 <= w-2 and not any("label" in c.gettags(i)
                        for i in c.find_overlapping(x0-2, y0-2, x1+2, y1+2))):
                    c.addtag_withtag("label", item)
                    break
                c.delete(item)

        # Keep repeated resets at the same T readable on the live map.
        marker_rows = {}
        for m in markers:
            px, py = to_px(m["x"], m["y"])
            col = "#ef4444" if m["kind"] in ("RESYNC", "FAULT") else "#f59e0b"
            c.create_polygon(px, py - 9, px - 8, py + 6, px + 8, py + 6, fill=col, outline="#0f172a")
            key = (round(px), round(py))
            row = marker_rows.get(key, 0)
            marker_rows[key] = row + 1
            side = 1 if px < w - 155 else -1
            c.create_text(px + side*10, py + row*(15 if py < h/2 else -15),
                          text=m["text"], fill=col, font=("Segoe UI", 8, "bold"),
                          anchor="w" if side == 1 else "e")

        rpx, rpy = to_px(rx, ry)
        if offset:
            c.create_line(*(to_px(p.real, p.imag) for p in track), fill="#34d399", width=3)
        tx, ty = to_px(rx + ux * 8, ry + uy * 8)
        ang = math.atan2(ty - rpy, tx - rpx)
        if packet and packet[0] == 5:
            # Interpolate the heading only within the observed pivot frames.
            start = end = self.view_step
            while start and (t.frames[start-1][1] or (0,))[0] == 5:
                start -= 1
            while end+1 < len(t.frames) and (t.frames[end+1][1] or (0,))[0] == 5:
                end += 1
            # Hold the incoming heading while braking, including live playback
            # before the first motor command of the turn has arrived.
            spins = [i for i in range(start, end+1)
                     if t.frames[i][1][3] != t.frames[i][1][4]]
            count = len(spins)
            elapsed = sum(i <= self.view_step for i in spins)
            progress = elapsed / (count if count and end+1 < len(t.frames) else max(10,count))
            # A trial records the intended move before the spin. Sample
            # counts alone understate U-turns on the replacement motors.
            about = count >= (10 if t.new_drive else 14)
            pivot_step = idx + int(offset > 0)
            if (t.new_drive or not offset) and pivot_step < len(t.snapshots) and "junction" in t.snapshots[pivot_step]:
                about = t.snapshots[pivot_step]["junction"][2] == 2
            if spins:
                first = t.frames[spins[0]][1]
                clockwise = first[3] > first[4]
            else:
                clockwise = snap.get("junction", (0, 0, 3))[2] == 1
            angle = (1 if clockwise else -1)*math.pi*(1 if about else 0.5)
            if angles:
                if pivot_step < len(angles.turns):
                    magnitude = abs(angles.turns[pivot_step])
                    angle = math.copysign(math.radians(magnitude), angle)
                    if end+1 == len(t.frames) and angles.sources[pivot_step] == "motor estimate":
                        progress = 1
            ang += angle*(progress if offset else progress-1)
        p1 = (rpx + 14 * math.cos(ang), rpy + 14 * math.sin(ang))
        p2 = (rpx + 9 * math.cos(ang + 2.4), rpy + 9 * math.sin(ang + 2.4))
        p3 = (rpx + 9 * math.cos(ang - 2.4), rpy + 9 * math.sin(ang - 2.4))
        c.create_polygon(*p1, *p2, *p3, fill="#34d399", outline="#ffffff", width=1.5)

        if t.replay and not t.have_samples:
            c.create_text(w/2, h/2+48, text="Enable t Stream before the run to capture replay.\nSelect Trial to see the learned map.",
                          fill="#cbd5e1", justify="center", font=("Segoe UI", 10))
        if angles and any(i <= idx for i in angles.drift):
            c.create_text(12, 30, anchor="nw", text="Orange dots = possible drift. Path estimated.",
                          fill="#fb923c", font=("Segoe UI", 9, "bold"))
        if t.partial or t.bad_packets or t.from_trial or (t.inferred and not t.replay):
            text = "Partial data" if t.partial or t.bad_packets else "Estimated data"
            if any(e.get("estimated") for e in edges):
                text += "   |   Orange = inferred leg"
            c.create_text(12, 10, anchor="nw", text=text, fill="#fb923c", font=("Segoe UI", 9, "bold"))

        # Bottom-left legend overlay
        c.create_text(
            12, h - 12, anchor="sw", fill="#94a3b8", font=("Segoe UI", 8),
            text=("Angles estimated   |   Yellow bend   |   Purple return   |   Double-click a visit to edit"
                  if angles else "Replay   /   Estimated from motor and sensor data   /   Distances in cm" if t.replay else
                  "Blue  1 pass    •    Purple  repeat    •    Yellow  unvisited exit    •    Green  robot"),

        )

    def _draw_sensors(self):
        if self.follow_live:
            state, mask, err, left, right, cm = (self.live_state, self.live_mask, self.live_err,
                                                  self.live_l, self.live_r, self.live_cm)
        else:
            idx, packet, _ = self._frame()
            state, mask, err, left, right, cm = packet or (
                9 if self.viewed().finished and idx == len(self.viewed().snapshots)-1 else 0,
                0, 0, 0, 0, 0)
        sc = self.sensor_canvas
        sc.delete("all")
        w = max(240, sc.winfo_width())
        box_w = (w - 40) / 8.0
        for i in range(8):
            x0 = 20 + i * box_w
            x1 = x0 + box_w - 4
            on = bool(mask & (1 << i))
            # The firmware always reports 1 for line. Change only the paint.
            light = on != self.black_line
            fill = "#f8fafc" if light else "#0f172a"
            fg = "#0f172a" if light else "#94a3b8"
            sc.create_rectangle(x0, 8, x1, 36, fill=fill, outline="#475569", width=1.5)
            sc.create_text((x0 + x1) / 2, 22, text=str(i), fill=fg, font=("Consolas", 9, "bold"))

        # Error slider bar (-112 to +112)
        sc.create_line(20, 56, w - 20, 56, fill="#475569", width=3)
        mid = w / 2.0
        sc.create_line(mid, 48, mid, 64, fill="#94a3b8", width=1.5)
        norm = max(-1.0, min(1.0, err / 112.0))
        ex = mid + norm * ((w - 40) / 2.0)
        sc.create_oval(ex - 6, 50, ex + 6, 62, fill="#38bdf8", outline="#ffffff")

        st_name = STATE_NAMES.get(state, str(state))
        if self.alt and state in (1, 2):
            samples = ("Black tape", "White tile") if self.black_line else ("White line", "Black floor")
            st_name = samples[state-1]
        self.sensor_info.config(
            text=f"State: {st_name}  |  Err: {err}  |  Leg: {cm} cm  |  Motors: L={left} R={right}"
        )

    def _update_summary(self):
        t = self.viewed()
        idx, _, _ = self._frame()
        snap = t.snapshots[idx]
        moves = snap["route"]
        route = " ".join(TURN_SHORT[m] for m in moves) or "—"
        title = ("Nano replay" if t.indexed and t.plan and t.duration else
                 "Replay estimate" if t.replay else "Trial trace (reduced)")
        status = []
        count = len(snap["nodes"])
        if self.angle_mode.get() != "Grid only":
            a = self.angle_trace()
            if not a.auto or a.mixed:
                count = idx+1-sum(i <= idx for i in a.links.keys() | a.drift)
                if any(i <= idx for i in a.drift):
                    title = "Estimated path / Nano turn list"
                    status.append("Possible drift. Check Raw angles")
            assumed = sum(v == "90 deg assumed" for v in a.sources[:idx+1])
            if a.auto:
                status.append("Auto angles (estimated)" if a.mixed else "Auto angles (grid)")
            else:
                status.append(f"Angle estimates at {a.quarter_ms} ms per quarter turn")
            if assumed:
                status.append(f"Assumed right angles {assumed}")
        if t.partial or t.bad_packets:
            status.append("Partial data")
        if t.bad_packets:
            status.append(f"{t.bad_packets} invalid packets")
        if t.inferred:
            status.append(f"Estimated decisions {t.inferred}")
        if t.from_trial:
            distances = ", ".join(str(e["cm"]) for e in t.edges if e.get("estimated"))
            status.append(f"Inferred from trial ~{distances} cm")
        if t.source:
            status.append(t.source)
        if t.missing_header:
            status.append("Replay start message missing" if t.replay else "Trial start missing")
        if t.start_unknown and not t.replay:
            status.append("Origin unknown. Read l after stop")
        if t.orientation_offset:
            status.append("Orientation estimated from replay")
        if t.duration is not None:
            status.append(f"{t.duration/1000:.2f} s")
        if t.expected is not None:
            status.append(f"Nano saved {t.expected} decisions")
        if t.plan and not t.replay:
            status.append("Nano plan received")
        if t.replay and not t.have_samples:
            status.append("No samples. Enable t Stream before starting.")
        if not t.replay and (self.tracker is self.replay or t.ended or t.partial) and not t.finished:
            status.append("No confirmed trial END")
        self.summary_var.set(
            f"{title}   |   {count} nodes   |   {len(moves)} moves\n"
            + route + "\n" + "   ·   ".join(status)
            + (f"\nResyncs {t.resync_count}    Line searches {t.search_count}    Pivot warnings {t.pivot_warning_count}"
               if not t.replay else "")
        )

    def _on_close(self):
        self.root.after_cancel(self.poll_job)
        self._pause()
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    app_root = tk.Tk()
    MazeVisualizerApp(app_root, black_line="--black-line" in sys.argv[1:],
                      alt_white="--alt-white" in sys.argv[1:])
    app_root.mainloop()
