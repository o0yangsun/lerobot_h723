"""Host characterization of real CDC RX callbacks and the vehicle task stream parser.

The vehicle review branch now uses an ISR-safe SPSC queue and task-side frame
assembly. The leader branch is intentionally left unchanged in this phase and
is tested as a known single-slot gap. No hardware or motors are used.
"""
import ctypes as C
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

VEHICLE_SHA = "5752bfb3c5aef1bb400ff7eab5bd0163f36ed786"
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


def compile_shared(root, name, source, include_dirs=()):
    cfile = root / f"{name}.c"
    sofile = root / f"{name}.so"
    cfile.write_text(source)
    command = [
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-fsanitize=undefined", "-fno-sanitize-recover=all", "-shared", "-fPIC",
    ]
    for directory in include_dirs:
        command += ["-I", str(directory)]
    command += [str(cfile), "-o", str(sofile)]
    subprocess.run(command, check=True)
    return C.CDLL(str(sofile))


def test_leader_single_slot(root):
    source = (leader / "USB_DEVICE/App/usbd_cdc_if.c").read_text()
    callback = extract(
        source, "static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)"
    )
    harness = r"""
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
static uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *h, uint8_t *p) {
    (void)h; (void)p; return USBD_OK;
}
static uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *h) {
    (void)h; return USBD_OK;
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
    lib = compile_shared(root, "leader_mailbox", harness)
    u8 = C.c_uint8
    lib.test_rx.argtypes = [C.POINTER(u8), C.c_uint32]
    lib.test_read.argtypes = [C.POINTER(u8), C.POINTER(C.c_uint32)]
    lib.test_read.restype = C.c_int
    first = bytes((0xFF, 0x05, 0x61, 0x1B, 0x11, 0x22))
    second = bytes((0xFF, 0x05, 0x61, 0x1B, 0x33, 0x44, 0x55))
    for packet in (first, second):
        buf = (u8 * len(packet)).from_buffer_copy(packet)
        lib.test_rx(buf, len(packet))
    out = (u8 * 2048)()
    length = C.c_uint32()
    assert lib.test_read(out, C.byref(length)) == 1
    assert bytes(out[: length.value]) == second
    print("leader: actual CDC callback still overwrites an unconsumed packet (known gap)")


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


def vehicle_harness(callback, parser, reset_fn, feed_fn):
    return r"""
#include <stdint.h>
#include <stddef.h>
#include <limits.h>
#include <string.h>
#include <stdbool.h>
#include "usb_cdc_rx_queue.h"
#define APP_RX_DATA_SIZE 2048u
#define USBD_OK 0
#define HEADER_SOF 0xFF
#define HEAD_BUF_LEN 4u
#define CRC_BUF_LEN 2u
#define USB_ARM_CMD_DATA_LEN 27u
enum {
    STEP_HEADER_SOF = 0, STEP_ADDRESS = 1, STEP_ID = 2,
    STEP_LEN = 3, STEP_DATA = 4, STEP_SC = 5, STEP_AC = 6
};
typedef struct { uint32_t unused; } USBD_HandleTypeDef;
static USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
static uint32_t fake_tick;
static uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *h, uint8_t *p) {
    (void)h; (void)p; return USBD_OK;
}
static uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *h) {
    (void)h; return USBD_OK;
}
uint32_t HAL_GetTick(void) { return fake_tick; }

static usb_cdc_rx_queue_t s_usb_cdc_rx_queue;
static volatile uint8_t s_usb_cdc_rx_queue_ready;
uint8_t USB_Received_Data[APP_RX_DATA_SIZE];
uint32_t USB_Received_Len;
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
typedef struct {
    uint8_t bytes[65];
    uint16_t used;
    uint32_t first_tick_ms;
} pc_rx_stream_t;
static pc_rx_stream_t pc_rx_stream;
static uint32_t active_epoch = 1u;

void uppack_pc_cmd_chassis_data(void) {}
void uppack_keyboard_data(void) {}
void uppack_pc_cmd_voice_control(void) {}
void UnpackPCData(void);
""" + callback + "\n" + parser + "\n" + reset_fn + "\n" + feed_fn + r"""
void test_init(void) {
    usb_cdc_rx_init(&s_usb_cdc_rx_queue);
    s_usb_cdc_rx_queue_ready = 1u;
    active_epoch = 1u;
    pc_rx_stream_reset();
}
void test_rx(const uint8_t *p, uint32_t n, uint32_t tick) {
    fake_tick = tick;
    CDC_Receive_HS((uint8_t *)p, &n);
}
void test_mark_reset(void) {
    usb_cdc_rx_note_link_reset_isr(&s_usb_cdc_rx_queue);
}
void test_drain(void) {
    uint32_t epoch = 0u;
    const bool fault = usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &epoch);
    if (fault || epoch != active_epoch) {
        pc_rx_stream_reset();
        active_epoch = epoch;
    }
    usb_cdc_rx_event_t event;
    while (usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event)) {
        if (event.epoch != active_epoch) {
            pc_rx_stream_reset();
            active_epoch = event.epoch;
        }
        pc_rx_stream_feed(&event);
    }
}
void test_set_target(float value) {
    for (unsigned i = 0; i < 6; ++i)
        receive_pc_cmd_arm_msg_data.joint_pos[i] = value;
}
void test_read_target(float *out) {
    for (unsigned i = 0; i < 6; ++i)
        out[i] = receive_pc_cmd_arm_msg_data.joint_pos[i];
}
"""


def test_vehicle_queue_and_stream(root):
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
    reset_fn = extract(tx, "static void pc_rx_stream_reset(void)")
    feed_fn = extract(tx, "static void pc_rx_stream_feed(const usb_cdc_rx_event_t *event)")
    lib = compile_shared(
        root, "vehicle_actual_queue_stream",
        vehicle_harness(callback, parser, reset_fn, feed_fn),
        [vehicle / "USB_DEVICE/App"],
    )
    u8 = C.c_uint8
    lib.test_init.argtypes = []
    lib.test_rx.argtypes = [C.POINTER(u8), C.c_uint32, C.c_uint32]
    lib.test_drain.argtypes = []
    lib.test_set_target.argtypes = [C.c_float]
    lib.test_read_target.argtypes = [C.POINTER(C.c_float)]
    lib.test_mark_reset.argtypes = []

    def inject(data, tick):
        buf = (u8 * len(data)).from_buffer_copy(data)
        lib.test_rx(buf, len(data), tick)

    def target():
        out = (C.c_float * 6)()
        lib.test_read_target(out)
        return list(out)

    frame_a = make_vehicle_frame((12345, -23456, 30000, -40000, 50000, -60000))
    frame_b = make_vehicle_frame((-76543, 65432, -54321, 43210, -32109, 21098))

    lib.test_init()
    lib.test_set_target(99.0)
    split = len(frame_a) // 2
    inject(frame_a[:split], 10)
    lib.test_drain()
    assert target() == [99.0] * 6
    inject(frame_a[split:], 11)
    lib.test_drain()
    assert abs(target()[0] - 1.2345) < 1e-6
    print("vehicle: actual task parser reassembles a 0x21 frame split across CDC callbacks")

    lib.test_init()
    lib.test_set_target(99.0)
    inject(frame_a, 20)
    inject(frame_b, 21)
    lib.test_drain()
    assert abs(target()[0] - (-7.6543)) < 1e-6
    print("vehicle: actual ISR queue preserves consecutive frames; task applies both in order")

    lib.test_init()
    lib.test_set_target(99.0)
    bad = bytearray(frame_a)
    bad[-1] ^= 0x80
    inject(bytes(bad), 30)
    lib.test_drain()
    assert target() == [99.0] * 6
    print("vehicle: corrupt checksum does not replace the last valid target")

    lib.test_init()
    lib.test_set_target(99.0)
    inject(frame_a[:split], 40)
    lib.test_drain()
    lib.test_mark_reset()
    lib.test_drain()
    inject(frame_a[split:], 41)
    lib.test_drain()
    assert target() == [99.0] * 6
    inject(frame_b, 42)
    lib.test_drain()
    assert abs(target()[0] - (-7.6543)) < 1e-6
    print("vehicle: USB reset flushes partial old frame; fresh complete frame is accepted")


def main():
    checked_head(vehicle, VEHICLE_SHA)
    checked_head(leader, LEADER_SHA)
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        test_leader_single_slot(root)
        test_vehicle_queue_and_stream(root)
    print("CDC receive characterization complete: vehicle queue/stream fixed in review branch; leader gap remains.")


if __name__ == "__main__":
    main()
