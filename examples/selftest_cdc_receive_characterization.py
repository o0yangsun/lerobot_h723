"""Host characterization of real CDC RX callbacks and the vehicle task stream parser.

The vehicle review branch now uses an ISR-safe SPSC queue and task-side frame
assembly. Both firmware review branches now have the same ISR-safe queue; the leader
production stream parser is separately exercised by review/wire/test_cdc_stream.py. No hardware or motors are used.
"""
import ctypes as C
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

VEHICLE_SHA = "d7484926df6c74e4757c4031ce8a5aec50d1ce85"
LEADER_SHA = "0ff4d64f66dc04091df65ef1c0ce684f574edcee"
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


def compile_shared(root, name, source, include_dirs=(), extra_flags=()):
    cfile = root / f"{name}.c"
    sofile = root / f"{name}.so"
    cfile.write_text(source)
    command = [
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
        "-fsanitize=undefined", "-fno-sanitize-recover=all", "-shared", "-fPIC",
    ]
    command += list(extra_flags)
    for directory in include_dirs:
        command += ["-I", str(directory)]
    command += [str(cfile), "-o", str(sofile)]
    subprocess.run(command, check=True)
    return C.CDLL(str(sofile))


def test_leader_queue(root):
    # Run the actual callback/queue test maintained beside the leader firmware.
    subprocess.run(
        [sys.executable, str(leader / "review/wire/test_rx_buffer.py")],
        check=True,
    )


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


def vehicle_harness(callback, control, parser, reset_fn, feed_fn):
    return r"""
#include <stdint.h>
#include <stddef.h>
#include <limits.h>
#include <string.h>
#include <stdbool.h>
#include "usb_cdc_rx_queue.h"
#define APP_RX_DATA_SIZE 2048u
#define USBD_OK 0
#define CDC_SEND_ENCAPSULATED_COMMAND 0x00u
#define CDC_GET_ENCAPSULATED_RESPONSE 0x01u
#define CDC_SET_COMM_FEATURE 0x02u
#define CDC_GET_COMM_FEATURE 0x03u
#define CDC_CLEAR_COMM_FEATURE 0x04u
#define CDC_SET_LINE_CODING 0x20u
#define CDC_GET_LINE_CODING 0x21u
#define CDC_SET_CONTROL_LINE_STATE 0x22u
#define CDC_SEND_BREAK 0x23u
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
static uint8_t s_cdc_dtr_state_known;
static uint8_t s_cdc_dtr_asserted;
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
""" + callback + "\n" + control + "\n" + parser + "\n" + reset_fn + "\n" + feed_fn + r"""
void test_init(void) {
    usb_cdc_rx_init(&s_usb_cdc_rx_queue);
    s_usb_cdc_rx_queue_ready = 1u;
    active_epoch = 1u;
    s_cdc_dtr_state_known = 0u;
    s_cdc_dtr_asserted = 0u;
    pc_rx_stream_reset();
}
void test_rx(const uint8_t *p, uint32_t n, uint32_t tick) {
    fake_tick = tick;
    CDC_Receive_HS((uint8_t *)p, &n);
}
int test_control(uint16_t state) {
    /* STM32 CDC callback receives the full SetupReq; wValue is byte 2..3. */
    uint8_t setup[8] = {
        0x21u, CDC_SET_CONTROL_LINE_STATE,
        (uint8_t)state, (uint8_t)(state >> 8),
        0u, 0u, 0u, 0u
    };
    return CDC_Control_HS(CDC_SET_CONTROL_LINE_STATE, setup, 0u);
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
uint32_t test_epoch(void) { return active_epoch; }
"""


def test_vehicle_queue_and_stream(root):
    tx = (vehicle / "USER/Task/Transmission/transmission_task.c").read_text()
    usb = (vehicle / "USB_DEVICE/App/usbd_cdc_if.c").read_text()
    callback = extract(
        usb, "static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)"
    )
    control = extract(
        usb, "static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length)"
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
        vehicle_harness(callback, control, parser, reset_fn, feed_fn),
        [vehicle / "USB_DEVICE/App"],
        extra_flags=("-Wno-unused-parameter",),
    )
    u8 = C.c_uint8
    lib.test_init.argtypes = []
    lib.test_rx.argtypes = [C.POINTER(u8), C.c_uint32, C.c_uint32]
    lib.test_drain.argtypes = []
    lib.test_set_target.argtypes = [C.c_float]
    lib.test_read_target.argtypes = [C.POINTER(C.c_float)]
    lib.test_mark_reset.argtypes = []
    lib.test_control.argtypes = [C.c_uint16]
    lib.test_epoch.restype = C.c_uint32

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

    # Execute the actual CDC control callback, queue and production task parser
    # together: DTR must discard both a partial frame and a whole queued target.
    lib.test_init()
    lib.test_set_target(99.0)
    assert lib.test_control(0x0001) == 0
    lib.test_drain()
    assert lib.test_epoch() == 2
    inject(frame_a, 50)
    lib.test_drain()
    assert abs(target()[0] - 1.2345) < 1e-6

    inject(frame_b[:split], 60)
    lib.test_drain()
    inject(frame_b, 61)  # queued but deliberately not drained
    assert lib.test_control(0x0000) == 0
    lib.test_drain()
    assert lib.test_epoch() == 3
    assert abs(target()[0] - 1.2345) < 1e-6

    assert lib.test_control(0x0001) == 0
    lib.test_drain()
    assert lib.test_epoch() == 4
    inject(frame_b[split:], 62)  # old suffix cannot complete the discarded frame
    lib.test_drain()
    assert abs(target()[0] - 1.2345) < 1e-6

    assert lib.test_control(0x0001) == 0
    assert lib.test_control(0x0003) == 0  # RTS-only change
    lib.test_drain()
    assert lib.test_epoch() == 4

    inject(frame_b, 63)
    lib.test_drain()
    assert abs(target()[0] - (-7.6543)) < 1e-6
    print("vehicle: actual CDC DTR -> queue -> production parser discards queued stale target and partial frame; fresh target accepted")

    # Sweep every possible cut in a 0x21 frame. The parser must forget any
    # prefix across DTR close/open, and an orphaned suffix must not update target.
    for cut in range(1, len(frame_b)):
        lib.test_init()
        lib.test_set_target(99.0)
        assert lib.test_control(0x0001) == 0
        lib.test_drain()
        assert lib.test_epoch() == 2
        inject(frame_a, 70)
        lib.test_drain()
        assert abs(target()[0] - 1.2345) < 1e-6

        inject(frame_b[:cut], 71)
        lib.test_drain()
        assert lib.test_control(0x0000) == 0
        lib.test_drain()
        assert lib.test_epoch() == 3
        assert abs(target()[0] - 1.2345) < 1e-6

        assert lib.test_control(0x0001) == 0
        lib.test_drain()
        assert lib.test_epoch() == 4
        inject(frame_b[cut:], 72)
        lib.test_drain()
        assert abs(target()[0] - 1.2345) < 1e-6

        # A SOF embedded in an orphaned suffix must not contaminate the next
        # frame either; a second boundary clears it before the fresh full frame.
        assert lib.test_control(0x0000) == 0
        lib.test_drain()
        assert lib.test_control(0x0001) == 0
        lib.test_drain()
        inject(frame_b, 73)
        lib.test_drain()
        assert abs(target()[0] - (-7.6543)) < 1e-6
    print(f"vehicle: DTR reset across all {len(frame_b) - 1} partial-frame split boundaries PASS")


def c_array(data):
    return "{" + ",".join(str(x) for x in data) + "}"


def test_vehicle_queue_watchdog(root):
    """Bridge actual CDC callback/queue metadata into the isolated watchdog model."""
    usb = (vehicle / "USB_DEVICE/App/usbd_cdc_if.c").read_text()
    callback = extract(
        usb, "static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)"
    )
    frame_a = make_vehicle_frame((12345, -23456, 30000, -40000, 50000, -60000))
    frame_b = make_vehicle_frame((-76543, 65432, -54321, 43210, -32109, 21098))

    preamble = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "usb_cdc_rx_queue.h"
#include "pc_rx_review.h"
#define APP_RX_DATA_SIZE 2048u
#define USBD_OK 0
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
static int8_t CDC_Receive_HS(uint8_t *Buf, uint32_t *Len);
static usb_cdc_rx_queue_t s_usb_cdc_rx_queue;
static volatile uint8_t s_usb_cdc_rx_queue_ready;
static pc_rx_review review;
static uint32_t active_epoch;
static unsigned accepted;
static uint8_t accepted_bytes[33];
static void sink(const uint8_t *p, size_t n) {
    assert(n == sizeof accepted_bytes);
    memcpy(accepted_bytes, p, n);
    ++accepted;
}
static void test_init(void) {
    usb_cdc_rx_init(&s_usb_cdc_rx_queue);
    s_usb_cdc_rx_queue_ready = 1u;
    active_epoch = 1u;
    accepted = 0u;
    memset(accepted_bytes, 0, sizeof accepted_bytes);
    pc_rx_init(&review, 200u);
    pc_rx_rearm(&review, active_epoch);
}
static void inject(const uint8_t *p, uint32_t len, uint32_t tick) {
    fake_tick = tick;
    (void)CDC_Receive_HS((uint8_t *)p, &len);
}
static void drain_events(void) {
    uint32_t epoch = 0u;
    const bool fault = usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &epoch);
    if (fault) {
        pc_rx_disconnect(&review);
        active_epoch = epoch;
        return;
    }
    assert(epoch == active_epoch);
    usb_cdc_rx_event_t event;
    while (usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event)) {
        assert(event.epoch == active_epoch);
        pc_rx_feed(&review, event.tick_ms, event.epoch, true,
                   event.data, event.len, sink);
    }
}
static bool held_is(const uint8_t expected[33]) {
    uint8_t held[33];
    return pc_rx_held(&review, held) &&
           memcmp(held, expected, sizeof held) == 0;
}
"""
    body = f"""
static const uint8_t frame_a[] = {c_array(frame_a)};
static const uint8_t frame_b[] = {c_array(frame_b)};
void run_test(void) {{
    const uint8_t junk = 0xA5u;
    uint8_t bad[sizeof frame_a];

    test_init();
    inject(frame_a, sizeof frame_a, 10u);
    drain_events();
    assert(accepted == 1u && review.guard.state == WD_ACTIVE);
    assert(review.guard.last == 10u && held_is(frame_a));

    /* A checksum-invalid packet must not replace or refresh the last valid command. */
    memcpy(bad, frame_a, sizeof bad);
    bad[sizeof bad - 1u] ^= 0x80u;
    inject(bad, sizeof bad, 100u);
    drain_events();
    assert(accepted == 1u && review.guard.last == 10u && held_is(frame_a));
    pc_rx_poll(&review, 210u);
    assert(review.guard.state == WD_TIMEOUT && !review.guard.armed);
    assert(held_is(frame_a));

    /* Once timed out, a queued target cannot silently reactivate the old session. */
    inject(frame_b, sizeof frame_b, 211u);
    drain_events();
    assert(accepted == 1u && review.guard.state == WD_TIMEOUT);
    assert(held_is(frame_a));

    /* Actual CDC queue overflow flushes packets and advances its transport epoch. */
    for (unsigned i = 0u; i < USB_CDC_RX_QUEUE_DEPTH - 1u; ++i)
        inject(&junk, 1u, 220u + i);
    inject(&junk, 1u, 300u);
    drain_events();
    assert(active_epoch == 2u && !review.guard.armed && held_is(frame_a));

    /* Explicit model rearm is required; an old-epoch target is rejected. */
    pc_rx_rearm(&review, active_epoch);
    pc_rx_feed(&review, 301u, 1u, true, frame_b, sizeof frame_b, sink);
    assert(accepted == 1u && review.guard.state == WD_WAIT && held_is(frame_a));

    inject(frame_b, sizeof frame_b, 302u);
    drain_events();
    assert(accepted == 2u && review.guard.state == WD_ACTIVE);
    assert(review.guard.last == 302u && held_is(frame_b));

    /* A caller-marked cache replay cannot refresh the active watchdog. */
    pc_rx_feed(&review, 303u, 2u, false, frame_a, sizeof frame_a, sink);
    assert(accepted == 2u && review.guard.last == 302u && held_is(frame_b));
    pc_rx_poll(&review, 502u);
    assert(review.guard.state == WD_TIMEOUT && held_is(frame_b));

    puts("actual CDC queue -> offline watchdog: invalid no-refresh, retained payload, overflow epoch fencing, explicit rearm PASS");
}}
"""
    lib = compile_shared(
        root, "vehicle_queue_watchdog",
        preamble + "\n" + callback + "\n" + body,
        [vehicle / "USB_DEVICE/App", vehicle / "review/watchdog"],
    )
    lib.run_test.argtypes = []
    lib.run_test()



def test_cdc_dtr_control(root, repo, label):
    """Execute the real CDC_Control_HS callback against the production queue header."""
    usb = (repo / "USB_DEVICE/App/usbd_cdc_if.c").read_text()
    callback = extract(
        usb, "static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length)"
    )
    preamble = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include "usb_cdc_rx_queue.h"
#define USBD_OK 0
#define CDC_SEND_ENCAPSULATED_COMMAND 0x00u
#define CDC_GET_ENCAPSULATED_RESPONSE 0x01u
#define CDC_SET_COMM_FEATURE 0x02u
#define CDC_GET_COMM_FEATURE 0x03u
#define CDC_CLEAR_COMM_FEATURE 0x04u
#define CDC_SET_LINE_CODING 0x20u
#define CDC_GET_LINE_CODING 0x21u
#define CDC_SET_CONTROL_LINE_STATE 0x22u
#define CDC_SEND_BREAK 0x23u
static usb_cdc_rx_queue_t s_usb_cdc_rx_queue;
static volatile uint8_t s_usb_cdc_rx_queue_ready;
static uint8_t s_cdc_dtr_state_known;
static uint8_t s_cdc_dtr_asserted;
"""
    body = r"""
void test_init(void) {
    usb_cdc_rx_init(&s_usb_cdc_rx_queue);
    s_usb_cdc_rx_queue_ready = 1u;
    s_cdc_dtr_state_known = 0u;
    s_cdc_dtr_asserted = 0u;
}
int test_control(uint16_t state) {
    /* STM32 USBD_CDC_Setup passes the full SetupReq when wLength == 0:
     * bmRequestType, bRequest, wValue[0..1], wIndex[0..1], wLength[0..1]. */
    uint8_t setup[8] = {
        0x21u, CDC_SET_CONTROL_LINE_STATE,
        (uint8_t)state, (uint8_t)(state >> 8),
        0u, 0u, 0u, 0u
    };
    return CDC_Control_HS(CDC_SET_CONTROL_LINE_STATE, setup, 0u);
}
int test_push(uint32_t tick) {
    const uint8_t bytes[3] = {0xFFu, 0x05u, 0x21u};
    return usb_cdc_rx_push_isr(&s_usb_cdc_rx_queue, tick, bytes, sizeof bytes) ? 1 : 0;
}
int test_take_fault(uint32_t *epoch) {
    return usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, epoch) ? 1 : 0;
}
int test_pop(uint32_t *epoch, uint32_t *tick) {
    usb_cdc_rx_event_t event;
    if (!usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event)) return 0;
    *epoch = event.epoch;
    *tick = event.tick_ms;
    return 1;
}
"""
    lib = compile_shared(
        root, f"{label}_cdc_dtr_control",
        preamble + "\n" + callback + "\n" + body,
        [repo / "USB_DEVICE/App"],
        extra_flags=("-Wno-unused-parameter",),
    )
    lib.test_init.argtypes = []
    lib.test_control.argtypes = [C.c_uint16]
    lib.test_push.argtypes = [C.c_uint32]
    lib.test_take_fault.argtypes = [C.POINTER(C.c_uint32)]
    lib.test_pop.argtypes = [C.POINTER(C.c_uint32), C.POINTER(C.c_uint32)]

    lib.test_init()
    assert lib.test_push(10) == 1
    assert lib.test_control(0x0001) == 0
    epoch = C.c_uint32()
    assert lib.test_take_fault(C.byref(epoch)) == 1 and epoch.value == 2
    tick = C.c_uint32()
    assert lib.test_pop(C.byref(epoch), C.byref(tick)) == 0

    # Repeated DTR and RTS-only changes must not create another epoch.
    assert lib.test_control(0x0001) == 0
    assert lib.test_control(0x0003) == 0
    assert lib.test_take_fault(C.byref(epoch)) == 0 and epoch.value == 2

    # DTR low (close), then high (open), each flushes pending packet snapshots.
    assert lib.test_push(20) == 1
    assert lib.test_control(0x0000) == 0
    assert lib.test_take_fault(C.byref(epoch)) == 1 and epoch.value == 3
    assert lib.test_pop(C.byref(epoch), C.byref(tick)) == 0

    assert lib.test_push(30) == 1
    assert lib.test_control(0x0001) == 0
    assert lib.test_take_fault(C.byref(epoch)) == 1 and epoch.value == 4
    assert lib.test_pop(C.byref(epoch), C.byref(tick)) == 0

    # A packet received after the boundary remains in the current epoch.
    assert lib.test_push(40) == 1
    assert lib.test_control(0x0003) == 0
    assert lib.test_take_fault(C.byref(epoch)) == 0 and epoch.value == 4
    assert lib.test_pop(C.byref(epoch), C.byref(tick)) == 1
    assert epoch.value == 4 and tick.value == 40
    print(f"{label}: actual CDC_Control_HS DTR close/open transitions flush stale queue entries PASS")




def test_vehicle_downstream_hold(root, vehicle):
    """Execute production unpack -> Topic publish/subscribe -> DMmotor PC branch."""
    tx = (vehicle / "USER/Task/Transmission/transmission_task.c").read_text(encoding="utf-8")
    dm = (vehicle / "USER/Task/DMmotor/DMmotor_task.c").read_text(encoding="utf-8")
    pub_fn = extract(tx, "static void transmission_topic_pub_push(void)")
    sub_fn = extract(dm, "static void DMmotor_topic_sub_pull(void)")
    parser = "\n".join(
        extract(tx, sig) for sig in (
            "static int32_t arm_read_i32_le(const uint8_t *p)",
            "void uppack_pc_cmd_arm_data(void)",
            "void UnpackPCData(void)",
            "void set_data(uint8_t rx_byte)",
        )
    )
    reset_fn = extract(tx, "static void pc_rx_stream_reset(void)")
    marker = "else if(dm_arm_feedback_pub_msg.arm_control_state == PC_based_Controller)//PC控制模式"
    start = dm.index(marker)
    end = dm.index("\n        else if(dm_arm_feedback_pub_msg.arm_control_state == MCU_based_Controller)", start)
    pc_branch = dm[start:end].replace(
        marker, "if (dm_arm_feedback_pub_msg.arm_control_state == PC_based_Controller)", 1
    )

    preamble = r"""
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <limits.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#define HEAD_BUF_LEN 4u
#define CRC_BUF_LEN 2u
#define USB_ARM_CMD_DATA_LEN 27u
#define HEADER_SOF 0xFFu
enum { STEP_HEADER_SOF=0, STEP_ADDRESS=1, STEP_ID=2, STEP_LEN=3, STEP_DATA=4, STEP_SC=5, STEP_AC=6 };
enum { User_defined_Controller=0, PC_based_Controller=1, MCU_based_Controller=2 };
enum { Motor1=0, Motor2=1, Motor3=2, Motor4=3, Motor5=4, Motor6=5, Motor7=6 };
#define AUTO_WAIT 0
typedef struct { int unused; } publisher_t;
typedef struct { int unused; } subscriber_t;
typedef struct { int unused; } hcan_t;
typedef struct { int unused; } DMmotorControl;
struct pc_cmd_arm_msg {
    float joint_pos[6];
    uint8_t control_state;
    int8_t gripper_torque_cmd;
    int8_t pc_ctrl_process_state;
};
struct cmd_chassis_msg { uint8_t unused[32]; };
struct pc_cmd_voice_control_msg { uint8_t unused[16]; };
struct pc_cmd_arm_msg receive_pc_cmd_arm_msg_data;
static struct pc_cmd_arm_msg topic_arm_cache;
struct pc_cmd_arm_msg dm_receive_pc_cmd_arm_msg_data;
static publisher_t pub_arm_obj, pub_other_obj[3];
static subscriber_t sub_arm_obj, sub_other_obj[4];
publisher_t *pc_cmd_arm_topic_publish=&pub_arm_obj;
publisher_t *pc_cmd_chassis_topic_publish=&pub_other_obj[0];
publisher_t *pc_cmd_voice_control_publisher=&pub_other_obj[1];
publisher_t *nuc_keyboard_publisher=&pub_other_obj[2];
subscriber_t *subscribe_cmd_pc_arm_topic=&sub_arm_obj;
subscriber_t *subscribe_ins_topic=&sub_other_obj[0];
subscriber_t *subscribe_arm_feedback_topic=&sub_other_obj[1];
subscriber_t *subscribe_movej_ref_topic=&sub_other_obj[2];
subscriber_t *publish_dm_arm_ctrl_mode_topic=&sub_other_obj[3];
subscriber_t *publish_gripper_ctrl_mode_topic=&sub_other_obj[0];
subscriber_t *publish_mcu_gripper_ctrl_mode_topic=&sub_other_obj[1];
static struct cmd_chassis_msg receive_pc_cmd_chassis_data;
static struct pc_cmd_voice_control_msg receive_pc_cmd_voice_control_data;
static uint16_t receive_pc_keyboard_data;
static uint8_t transmission_subscribe_ins_data[64], transmission_subscribe_arm_feedback_data[64];
static uint8_t dmmotor_subscribe_movej_ref_data[128];
static int arm_control_state, gripper_state, mcu_gripper_state;
static struct { int arm_control_state; } dm_arm_feedback_pub_msg;
static float dm_pc_motor_angles[6];
static DMmotorControl motor_controls[7];
static hcan_t hfdcan2, hfdcan3;
static float applied_deg[6];
static unsigned applied_calls[6];
static int8_t applied_gripper_torque;
static unsigned applied_gripper_calls;
static int auto_ctrl_mode, pc_ctrl_process_last_state;
static uint8_t USB_Received_Data[2048], Rx_data[64];
static uint32_t USB_Received_Len, num_count, sum_check, addr_check, arm_cmd_len_bad_cnt;
static uint8_t Data_len;
static struct { uint8_t bytes[65]; uint16_t used; uint32_t first_tick_ms; } pc_rx_stream;
void set_data(uint8_t rx_byte);
void UnpackPCData(void);
void uppack_pc_cmd_arm_data(void);
static uint8_t pub_push_msg(publisher_t *pub, void *data) {
    if (pub == pc_cmd_arm_topic_publish) memcpy(&topic_arm_cache, data, sizeof topic_arm_cache);
    return 1u;
}
static uint8_t sub_get_msg(subscriber_t *sub, void *data) {
    if (sub == subscribe_cmd_pc_arm_topic) memcpy(data, &topic_arm_cache, sizeof topic_arm_cache);
    return 1u;
}
void DMcontrol_motor_1(hcan_t *h, DMmotorControl *m, float v) {(void)h;(void)m;applied_deg[0]=v;applied_calls[0]++;}
void DMcontrol_motor_2(hcan_t *h, DMmotorControl *m, float v) {(void)h;(void)m;applied_deg[1]=v;applied_calls[1]++;}
void DMcontrol_motor_3(hcan_t *h, DMmotorControl *m, float v) {(void)h;(void)m;applied_deg[2]=v;applied_calls[2]++;}
void DMcontrol_motor_4(hcan_t *h, DMmotorControl *m, float v) {(void)h;(void)m;applied_deg[3]=v;applied_calls[3]++;}
void DMcontrol_motor_5(hcan_t *h, DMmotorControl *m, float v) {(void)h;(void)m;applied_deg[4]=v;applied_calls[4]++;}
void DMcontrol_motor_6(hcan_t *h, DMmotorControl *m, float v) {(void)h;(void)m;applied_deg[5]=v;applied_calls[5]++;}
void DMcontrol_motor_7(hcan_t *h, int8_t v) {(void)h;applied_gripper_torque=v;applied_gripper_calls++;}
void uppack_pc_cmd_chassis_data(void) {}
void uppack_keyboard_data(void) {}
void uppack_pc_cmd_voice_control(void) {}
"""
    frame_a = make_vehicle_frame((12345, -23456, 30000, -40000, 50000, -60000),
                                 effort=-12, control=1, process=6)
    frame_b = make_vehicle_frame((-76543, 65432, -54321, 43210, -32109, 21098),
                                 effort=37, control=1, process=0)
    c_source = preamble + "\n" + parser + "\n" + reset_fn + "\n" + pub_fn + "\n" + sub_fn
    c_source += "\nvoid dmmotor_pc_step(void) {\n" + pc_branch + "\n}\n"
    c_source += f"""
static const uint8_t frame_a[] = {{{",".join(map(str, frame_a))}}};
static const uint8_t frame_b[] = {{{",".join(map(str, frame_b))}}};
static void parse(const uint8_t *p, size_t n) {{
    memcpy(USB_Received_Data, p, n);
    USB_Received_Len = (uint32_t)n;
    UnpackPCData();
}}
static void publish_consume_and_apply(void) {{
    transmission_topic_pub_push();
    DMmotor_topic_sub_pull();
    dmmotor_pc_step();
}}
static void check_applied(const int32_t raw[6], int8_t torque) {{
    for (unsigned i=0; i<6; ++i) {{
        const float expected = ((float)raw[i] / 10000.0f) * 57.3f;
        assert(applied_calls[i] > 0u);
        assert(applied_deg[i] > expected - 0.001f && applied_deg[i] < expected + 0.001f);
    }}
    assert(applied_gripper_calls > 0u && applied_gripper_torque == torque);
}}
int main(void) {{
    const int32_t raw_a[6] = {{12345,-23456,30000,-40000,50000,-60000}};
    const int32_t raw_b[6] = {{-76543,65432,-54321,43210,-32109,21098}};
    dm_arm_feedback_pub_msg.arm_control_state = PC_based_Controller;
    parse(frame_a, sizeof frame_a);
    assert(arm_cmd_len_bad_cnt == 0u);
    assert(receive_pc_cmd_arm_msg_data.joint_pos[0] > 1.2344f &&
           receive_pc_cmd_arm_msg_data.joint_pos[0] < 1.2346f);
    assert(receive_pc_cmd_arm_msg_data.gripper_torque_cmd == -12);
    assert(receive_pc_cmd_arm_msg_data.pc_ctrl_process_state == 6);
    publish_consume_and_apply();
    check_applied(raw_a, -12);
    assert(auto_ctrl_mode == AUTO_WAIT && pc_ctrl_process_last_state == 6);

    /* The production DTR/reset path calls this parser reset. It must not erase
       the last decoded command; prove the real Topic publisher/subscriber and
       PC control branch keep applying the same six targets and gripper torque. */
    pc_rx_stream_reset();
    memset(&dm_receive_pc_cmd_arm_msg_data, 0, sizeof dm_receive_pc_cmd_arm_msg_data);
    memset(dm_pc_motor_angles, 0, sizeof dm_pc_motor_angles);
    publish_consume_and_apply();
    check_applied(raw_a, -12);

    /* A corrupt new frame cannot replace the last accepted command. */
    uint8_t bad[sizeof frame_b];
    memcpy(bad, frame_b, sizeof bad);
    bad[sizeof bad - 1u] ^= 0x80u;
    parse(bad, sizeof bad);
    publish_consume_and_apply();
    check_applied(raw_a, -12);

    /* A later valid frame flows through the same production chain and replaces it. */
    parse(frame_b, sizeof frame_b);
    publish_consume_and_apply();
    check_applied(raw_b, 37);
    puts("vehicle: production UnpackPCData -> Topic pub/sub -> DMmotorTask PC branch retains last target across parser/DTR reset and updates on fresh frame PASS");
    return 0;
}}
"""
    with tempfile.TemporaryDirectory() as d:
        cfile = Path(d) / "vehicle_downstream_hold.c"
        exe = Path(d) / "vehicle_downstream_hold"
        cfile.write_text(c_source, encoding="utf-8")
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
             "-fsanitize=undefined", "-fno-sanitize-recover=all",
             str(cfile), "-o", str(exe), "-lm"],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


def main():
    checked_head(vehicle, VEHICLE_SHA)
    checked_head(leader, LEADER_SHA)
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        test_leader_queue(root)
        test_vehicle_queue_and_stream(root)
        test_vehicle_downstream_hold(root, vehicle)
        test_vehicle_queue_watchdog(root)
        test_cdc_dtr_control(root, vehicle, "vehicle")
        test_cdc_dtr_control(root, leader, "leader")
    print("CDC receive characterization complete: both firmware review branches preserve CDC packet ownership; leader production stream verified separately.")


if __name__ == "__main__":
    main()
