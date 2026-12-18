"""Characterize current production CDC receive mailbox behavior.

This is a known-gap reproduction, not a pass claim for the production RX path.
It extracts the real CDC callback and the vehicle's real frame parser, then
runs them with host stubs. No USB peripheral, RTOS scheduler, or motor is used.
"""
import ctypes as C
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

VEHICLE_SHA = "fe41b94880f46083fd47309a497d3501d8011c58"
LEADER_SHA = "18a3e885fb014a6a73af05ae6b5c59cbbc2aef5d"
vehicle, leader = map(Path, sys.argv[1:3])


def checked_head(path, expected):
    actual = subprocess.check_output(
        ["git", "-C", str(path), "rev-parse", "HEAD"], text=True
    ).strip()
    assert actual == expected, (path, actual, expected)


def extract(source, signature):
    for marker in (signature + "\n{", signature + " {"):
        if marker in source:
            start = source.index(marker)
            break
    else:
        raise AssertionError(f"function definition not found: {signature}")
    end = source.index("\n}", start) + 2
    return source[start:end]


def compile_shared(root, name, source):
    cfile = root / f"{name}.c"
    sofile = root / f"{name}.so"
    cfile.write_text(source)
    subprocess.run(
        [
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
            "-fsanitize=undefined", "-fno-sanitize-recover=all",
            "-shared", "-fPIC", str(cfile), "-o", str(sofile),
        ],
        check=True,
    )
    return C.CDLL(str(sofile))


def callback_harness(callback):
    return r"""
#include <stdint.h>
#include <string.h>
#define APP_RX_DATA_SIZE 2048u
#define USBD_OK 0
typedef struct { uint32_t unused; } USBD_HandleTypeDef;
static USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
uint8_t USB_Received_Data[APP_RX_DATA_SIZE];
uint32_t USB_Received_Len;
volatile uint8_t USB_Data_Ready_Flag;
static uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *d, uint8_t *p) {
    (void)d; (void)p; return USBD_OK;
}
static uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *d) {
    (void)d; return USBD_OK;
}
""" + callback + r"""
void test_rx(const uint8_t *p, uint32_t n) {
    CDC_Receive_HS((uint8_t *)p, &n);
}
int test_read(uint8_t *p, uint32_t *n) {
    if (!USB_Data_Ready_Flag) return 0;
    *n = USB_Received_Len;
    memcpy(p, USB_Received_Data, *n);
    return 1;
}
"""


def test_single_slot(root, repo_name, repo):
    source = (repo / "USB_DEVICE/App/usbd_cdc_if.c").read_text()
    callback = extract(
        source, "static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)"
    )
    lib = compile_shared(root, f"{repo_name}_mailbox", callback_harness(callback))
    u8 = C.c_uint8
    lib.test_rx.argtypes = [C.POINTER(u8), C.c_uint32]
    lib.test_read.argtypes = [C.POINTER(u8), C.POINTER(C.c_uint32)]
    lib.test_read.restype = C.c_int

    first = bytes((0xFF, 0x05, 0x21, 0x1B, 0x11, 0x22))
    second = bytes((0xFF, 0x05, 0x21, 0x1B, 0x33, 0x44, 0x55))
    for packet in (first, second):
        buf = (u8 * len(packet)).from_buffer_copy(packet)
        lib.test_rx(buf, len(packet))
    out = (u8 * 2048)()
    length = C.c_uint32()
    assert lib.test_read(out, C.byref(length)) == 1
    observed = bytes(out[: length.value])
    assert observed == second and observed != first
    print(f"{repo_name}: actual CDC callback overwrites an unconsumed packet (reproduced)")


def make_vehicle_frame(angles, effort=-12, control=1, process=0):
    payload = struct.pack("<6i", *angles) + bytes((effort & 0xFF, control, process))
    assert len(payload) == 27
    prefix = bytes((0xFF, 0x05, 0x21, len(payload))) + payload
    s = sum(prefix) & 0xFF
    acc = 0
    a = 0
    for value in prefix:
        acc = (acc + value) & 0xFF
        a = (a + acc) & 0xFF
    return prefix + bytes((s, a))


def vehicle_parser_harness(callback, parser_source):
    return r"""
#include <stdint.h>
#include <limits.h>
#include <string.h>
#define APP_RX_DATA_SIZE 2048u
#define USBD_OK 0
#define HEADER_SOF 0xFF
#define HEAD_BUF_LEN 4
#define USB_ARM_CMD_DATA_LEN 27
enum {
    STEP_HEADER_SOF = 0, STEP_ADDRESS = 1, STEP_ID = 2,
    STEP_LEN = 3, STEP_DATA = 4, STEP_SC = 5, STEP_AC = 6
};
typedef struct { uint32_t unused; } USBD_HandleTypeDef;
static USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
uint8_t USB_Received_Data[APP_RX_DATA_SIZE];
uint32_t USB_Received_Len;
volatile uint8_t USB_Data_Ready_Flag;
static uint8_t Rx_data[64];
static uint8_t Data_len;
static uint32_t num_count, sum_check, addr_check;
uint32_t arm_cmd_len_bad_cnt;
struct pc_cmd_arm_msg {
    float joint_pos[6];
    uint8_t control_state;
    int8_t gripper_torque_cmd;
    int8_t pc_ctrl_process_state;
};
static struct pc_cmd_arm_msg receive_pc_cmd_arm_msg_data;
static uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *d, uint8_t *p) {
    (void)d; (void)p; return USBD_OK;
}
static uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *d) {
    (void)d; return USBD_OK;
}
void uppack_pc_cmd_chassis_data(void) {}
void uppack_keyboard_data(void) {}
void uppack_pc_cmd_voice_control(void) {}
""" + callback + "\n" + parser_source + r"""
void test_receive_only(const uint8_t *p, uint32_t n) {
    CDC_Receive_HS((uint8_t *)p, &n);
}
void test_consume(void) {
    if (USB_Data_Ready_Flag == 1) {
        UnpackPCData();
        USB_Received_Len = 0;
        USB_Data_Ready_Flag = 0;
    }
}
void test_receive_consume(const uint8_t *p, uint32_t n) {
    test_receive_only(p, n);
    test_consume();
}
void test_reset_target(float value) {
    for (unsigned i = 0; i < 6; ++i)
        receive_pc_cmd_arm_msg_data.joint_pos[i] = value;
}
void test_read_target(float *p) {
    for (unsigned i = 0; i < 6; ++i)
        p[i] = receive_pc_cmd_arm_msg_data.joint_pos[i];
}
"""


def test_vehicle_parser(root):
    tx = (vehicle / "USER/Task/Transmission/transmission_task.c").read_text()
    usb = (vehicle / "USB_DEVICE/App/usbd_cdc_if.c").read_text()
    callback = extract(
        usb, "static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)"
    )
    parser = "\n".join(
        extract(tx, signature)
        for signature in (
            "static int32_t arm_read_i32_le(const uint8_t *p)",
            "void uppack_pc_cmd_arm_data(void)",
            "void set_data(uint8_t rx_byte)",
            "void UnpackPCData(void)",
        )
    )
    lib = compile_shared(root, "vehicle_actual_parser", vehicle_parser_harness(callback, parser))
    u8 = C.c_uint8
    lib.test_receive_only.argtypes = [C.POINTER(u8), C.c_uint32]
    lib.test_receive_consume.argtypes = [C.POINTER(u8), C.c_uint32]
    lib.test_reset_target.argtypes = [C.c_float]
    lib.test_read_target.argtypes = [C.POINTER(C.c_float)]

    def read_target():
        out = (C.c_float * 6)()
        lib.test_read_target(out)
        return list(out)

    frame_a = make_vehicle_frame((12345, -23456, 30000, -40000, 50000, -60000))
    frame_b = make_vehicle_frame((-76543, 65432, -54321, 43210, -32109, 21098))

    lib.test_reset_target(99.0)
    buf = (u8 * len(frame_a)).from_buffer_copy(frame_a)
    lib.test_receive_consume(buf, len(frame_a))
    assert abs(read_target()[0] - 1.2345) < 1e-6
    print("vehicle: actual parser accepts a complete 0x21 frame delivered in one callback")

    lib.test_reset_target(99.0)
    split = len(frame_a) // 2
    for chunk in (frame_a[:split], frame_a[split:]):
        part = (u8 * len(chunk)).from_buffer_copy(chunk)
        lib.test_receive_consume(part, len(chunk))
    assert read_target() == [99.0] * 6
    print("vehicle: actual parser loses a frame split across two callbacks (reproduced)")

    lib.test_reset_target(99.0)
    for packet in (frame_a, frame_b):
        part = (u8 * len(packet)).from_buffer_copy(packet)
        lib.test_receive_only(part, len(packet))
    lib.test_consume()
    assert abs(read_target()[0] - (-7.6543)) < 1e-6
    print("vehicle: two callbacks before task consumption retain only the latest frame (reproduced)")


def main():
    checked_head(vehicle, VEHICLE_SHA)
    checked_head(leader, LEADER_SHA)
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        test_single_slot(root, "vehicle", vehicle)
        test_single_slot(root, "leader", leader)
        test_vehicle_parser(root)
    print("CDC receive characterization complete: known gaps reproduced; no firmware behavior changed.")


if __name__ == "__main__":
    main()
