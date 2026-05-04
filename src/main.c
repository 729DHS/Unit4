/**
 * @file main.c
 * @brief Unit4: DM4310 左右腿关节同步 — 左腿跟随右腿运动
 *
 * 上电 bringup -> 捕获零点 -> 右腿自由(用户手拖) -> 左腿镜像跟随
 * 串口输入 'z' 重新捕获零点
 * 左右电机镜像安装，转动方向相反 (MIRROR_SIGN = -1.0)
 */
#include "dm4310_motor.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

/* 左腿跟随刚度，右腿自由 (KP=0 零力矩) */
#define LEFT_HOLD_KP   90.0f
#define LEFT_HOLD_KD   1.8f
#define RIGHT_FREE_KP  0.0f
#define RIGHT_FREE_KD  0.0f

/* 左右镜像: 左腿转动方向与右腿相反 */
#define MIRROR_SIGN (-1.0f)

#define CTRL_PERIOD_MS  10
#define PRINT_PERIOD_MS 100
#define ZERO_CHAR       'z'

static const struct device *const console_uart = DEVICE_DT_GET(DT_NODELABEL(usart6));
static float zero_rad[DM4310_MOTOR_COUNT];
static uint8_t zero_valid;

static void capture_zero(void)
{
	for (int i = 0; i < DM4310_MOTOR_COUNT; i++) {
		zero_rad[i] = g_dm4310.motor[i].pos_rad;
	}
	zero_valid = 1U;
	printk("Zero captured!\n");
}

static float relative_angle(uint8_t idx)
{
	if (!zero_valid) {
		return 0.0f;
	}
	return g_dm4310.motor[idx].pos_rad - zero_rad[idx];
}

static void check_serial_input(void)
{
	uint8_t c;

	if (!device_is_ready(console_uart)) {
		return;
	}

	while (uart_poll_in(console_uart, &c) == 0) {
		if (c == ZERO_CHAR) {
			capture_zero();
		}
	}
}

static void sync_left_to_right(void)
{
	float target[DM4310_MOTOR_COUNT];

	if (!zero_valid) {
		return;
	}

	/* 右腿相对角度 */
	float r1_rel = relative_angle(2); /* 右关节1 */
	float r2_rel = relative_angle(3); /* 右关节2 */

	/* 左腿目标 = 零点 + 镜像偏移 (方向相反) */
	target[0] = zero_rad[0] + MIRROR_SIGN * r1_rel;
	target[1] = zero_rad[1] + MIRROR_SIGN * r2_rel;

	/* 右腿保持在当前位置 (但 KP=0 所以实际自由) */
	target[2] = g_dm4310.motor[2].pos_rad;
	target[3] = g_dm4310.motor[3].pos_rad;

	dm4310_hold_positions(target);
}

void main(void)
{
	int ret;

	printk("=== Unit4: DM4310 Left-Right Leg Sync ===\n");

	if (!device_is_ready(console_uart)) {
		printk("WARN: console UART not ready\n");
	}

	ret = dm4310_init();
	if (ret < 0) {
		printk("DM4310 init failed: %d\n", ret);
		return;
	}
	printk("DM4310 driver initialized\n");

	printk("Bringing up motors...\n");
	while (!g_dm4310.bringup_done) {
		dm4310_poll_rx();
		dm4310_tick();
		k_sleep(K_MSEC(2));
	}

	printk("Bringup done. Motors online: 0x%x\n", g_dm4310.online_mask);
	capture_zero();

	/* 配置左腿高刚度跟随，右腿零力矩自由 */
	g_dm4310.hold_kp[0] = LEFT_HOLD_KP;
	g_dm4310.hold_kd[0] = LEFT_HOLD_KD;
	g_dm4310.hold_kp[1] = LEFT_HOLD_KP;
	g_dm4310.hold_kd[1] = LEFT_HOLD_KD;
	g_dm4310.hold_kp[2] = RIGHT_FREE_KP;
	g_dm4310.hold_kd[2] = RIGHT_FREE_KD;
	g_dm4310.hold_kp[3] = RIGHT_FREE_KP;
	g_dm4310.hold_kd[3] = RIGHT_FREE_KD;

	printk("Sync active: left leg follows right leg (mirror)\n");

	uint32_t last_print = k_uptime_get_32();

	while (1) {
		dm4310_poll_rx();
		sync_left_to_right();
		dm4310_tick();
		check_serial_input();

		uint32_t now = k_uptime_get_32();
		if (now - last_print >= PRINT_PERIOD_MS) {
			last_print = now;
			printk("L1:%.3f(%.3f) L2:%.3f(%.3f) R1:%.3f(%.3f) R2:%.3f(%.3f)\n",
			       (double)g_dm4310.motor[0].pos_rad, (double)relative_angle(0),
			       (double)g_dm4310.motor[1].pos_rad, (double)relative_angle(1),
			       (double)g_dm4310.motor[2].pos_rad, (double)relative_angle(2),
			       (double)g_dm4310.motor[3].pos_rad, (double)relative_angle(3));
		}

		k_sleep(K_MSEC(CTRL_PERIOD_MS));
	}
}
