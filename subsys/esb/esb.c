/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */
#include <errno.h>
#include <nrf.h>
#include <esb.h>
#include <stddef.h>
#include <string.h>
#include <nrf_erratas.h>

#include <hal/nrf_radio.h>
#include <hal/nrf_timer.h>
#include <nrfx_timer.h>

#ifdef NRF53_SERIES
#include "hal/nrf_vreqctrl.h"
#endif /* NRF53_SERIES */

#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/mbox.h>

#include <mpsl_fem_protocol_api.h>

#include "esb_peripherals.h"
#include "esb_ppi_api.h"

LOG_MODULE_REGISTER(esb, CONFIG_ESB_LOG_LEVEL);

/* Constants */

/* 2 Mb RX wait for acknowledgment time-out value.
 * Smallest reliable value: 160.
 *
 * pixel_slime 实验记录（2026-12-05，issue #3）：曾试 160 → 300（CC0=313µs），
 * **实测无效且更差**——8 台 60s 精确 ACK 失败率 9.7% → 13.8%（相对 +42%），
 * acked_success/60s 1025 → 875；TDMA miss 仍 0、对时未受扰（无附带损伤）。
 * 原因推断：① CC0 定时器在 radio 进入 RX（ramp 124µs）后才起算，实际窗口已约
 * 297µs，加到 437µs 收益有限；② 多出的 140µs/ACKed 包 RX 暴露会伸进邻槽
 * （TX 起点最晚 +300µs 时 RX 延到 +757µs），增加误收邻槽流量/ACK-for-neighbor
 * 的机会，并使每 ACKed 包 radio 占用 317→457µs，挤压 600µs 槽内容量。
 * → 失败主因不是「ACK 迟到」，而是「ACK 从未发出/空中丢失」，加宽接收窗治不了。
 * 已回退为 160。**勿再尝试加宽 ACK 接收窗。**
 */
#define RX_ACK_TIMEOUT_US_2MBPS 160
/* 1 Mb RX wait for acknowledgment time-out value. */
#define RX_ACK_TIMEOUT_US_1MBPS 300
/* 250 Kb RX wait for acknowledgment time-out value. */
#define RX_ACK_TIMEOUT_US_250KBPS 300
/* 1 Mb RX wait for acknowledgment time-out (combined with BLE). */
#define RX_ACK_TIMEOUT_US_1MBPS_BLE 300
/* 4 Mb RX wait for acknowledgment time-out value. */
#define RX_ACK_TIMEOUT_US_4MBPS 160

/* Minimum retransmit time */
#define RETRANSMIT_DELAY_MIN 435

/* Radio Tx ramp-up time in microseconds. */
#define TX_RAMP_UP_TIME_US 129

/* Radio Rx fast ramp-up time in microseconds. */
#define TX_FAST_RAMP_UP_TIME_US 40

/* Radio Rx ramp-up time in microseconds. */
#define RX_RAMP_UP_TIME_US 124

/* Radio Rx fast ramp-up time in microseconds（pixel_slime task-69：与
 * nrf/lib/fem_al/radio_def.h 中 RX_2M_FAST/RX_1M_FAST=40µs 及 esb.h 中
 * “RXEN 130→40µs”一致；FEM 事件 end 必须跟随真实 radio ramp，否则 LNA/PA
 * 会晚于 radio 就绪） */
#define RX_FAST_RAMP_UP_TIME_US 40

/* Interrupt flags */
/* Interrupt mask value for TX success. */
#define INT_TX_SUCCESS_MSK BIT(0)
/* Interrupt mask value for TX failure. */
#define INT_TX_FAILED_MSK BIT(1)
/* Interrupt mask value for RX_DR. */
#define INT_RX_DATA_RECEIVED_MSK BIT(2)

/* Mask value to signal updating BASE0 radio address. */
#define ADDR_UPDATE_MASK_BASE0  BIT(0)
/* Mask value to signal updating BASE1 radio address. */
#define ADDR_UPDATE_MASK_BASE1  BIT(1)
/* Mask value to signal updating radio prefixes. */
#define ADDR_UPDATE_MASK_PREFIX BIT(2)

/* Radio address event latency in microseconds. */
#define ADDR_EVENT_LATENCY_US (13)

 /* The maximum value for PID. */
#define PID_MAX 3

#define BIT_MASK_UINT_8(x) (0xFF >> (8 - (x)))

/* Radio base frequency. */
#define RADIO_BASE_FREQUENCY 2400UL

/* NRF5340 Radio high voltage gain. */
#define NRF5340_HIGH_VOLTAGE_GAIN 3

/* Fast switching is available for the nRF54H20 SoC.
 * The nRF54H20 is a non-RSSISTOP device.
 */
#if defined(RADIO_SHORTS_DISABLED_RSSISTOP_Msk)
#define RADIO_SHORTS_COMMON                                                                        \
		(NRF_RADIO_SHORT_READY_START_MASK | ESB_SHORT_DISABLE_MASK |                       \
		NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK | NRF_RADIO_SHORT_DISABLED_RSSISTOP_MASK)
#else
/* Devices without RSSISTOP task will stop RSSI measurement after specific period. */
#define RADIO_SHORTS_FAST_SWITCHING_NO_RSSISTOP                                                    \
		(NRF_RADIO_SHORT_READY_START_MASK | NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK)
#define RADIO_SHORTS_NO_FAST_SWITCHING_NO_RSSISTOP                                                 \
		(NRF_RADIO_SHORT_READY_START_MASK | ESB_SHORT_DISABLE_MASK |                       \
		NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK)

#define RADIO_SHORTS_COMMON                                                                        \
		(IS_ENABLED(CONFIG_ESB_FAST_SWITCHING) ? RADIO_SHORTS_FAST_SWITCHING_NO_RSSISTOP : \
							 RADIO_SHORTS_NO_FAST_SWITCHING_NO_RSSISTOP)
#endif  /* !defined(RADIO_SHORTS_DISABLED_RSSISTOP_Msk) */

/* Flag for changing radio channel. */
#define RF_CHANNEL_UPDATE_FLAG 0

/* Empty trim value */
#define TRIM_VALUE_EMPTY 0xFFFFFFFF

#define ERRATA_216_PRESENT DT_NODE_HAS_STATUS(DT_NODELABEL(cpurad_cpusys_errata216_mboxes), okay)
#define ERRATA_216_RADIO_ENABLE_DELAY_US	40
#define ERRATA_216_MIN_TIME_TO_DISABLE_US	100

/* Internal Enhanced ShockBurst module state. */
enum esb_state {
	ESB_STATE_IDLE,		/* Idle. */
	ESB_STATE_PTX_TX,       /* Transmitting without acknowledgment. */
	ESB_STATE_PTX_TX_ACK,   /* Transmitting with acknowledgment. */
	ESB_STATE_PTX_RX_ACK,   /* Transmitting with acknowledgment and
				 * reception of payload with the
				 * acknowledgment response.
				 */
	ESB_STATE_PRX,		/* Receiving packets without ACK. */
	ESB_STATE_PRX_SEND_ACK, /* Transmitting ACK in RX mode. */
	ESB_STATE_PTX_TXIDLE,   /* Transmitter stage is idle but enabled */
};

/* Pipe info PID and CRC and acknowledgment payload. */
struct pipe_info {
	uint16_t crc;	  /* CRC of the last received packet.
			   * Used to detect retransmits.
			   */
	uint8_t pid;	  /* Packet ID of the last received packet
			   * Used to detect retransmits.
			   */
	bool ack_payload; /* State of the transmission of ACK payloads. */
};

/* Structure used by the PRX to organize ACK payloads for multiple pipes. */
struct payload_wrap {
	/* Pointer to the ACK payload. */
	struct esb_payload  *p_payload;
	/* Value used to determine if the current payload pointer is used. */
	bool in_use;
	/* Pointer to the next ACK payload queued on the same pipe. */
	struct payload_wrap *p_next;
};

/* First-in, first-out queue of payloads to be transmitted. */
struct payload_tx_fifo {
	 /* Payload queue */
	struct esb_payload *payload[CONFIG_ESB_TX_FIFO_SIZE];

	uint32_t back;	/* Back of the queue (last in). */
	uint32_t front;	/* Front of queue (first out). */
	uint32_t count;	/* Number of elements in the queue. */
};

/* First-in, first-out queue of received payloads. */
struct payload_rx_fifo {
	 /* Payload queue */
	struct esb_payload *payload[CONFIG_ESB_RX_FIFO_SIZE];

	uint32_t back;	/* Back of the queue (last in). */
	uint32_t front;	/* Front of queue (first out). */
	uint32_t count;	/* Number of elements in the queue. */
};

/* Fixed radio PDU header definition. */
struct esb_radio_fixed_pdu {
	/* Packet ID of the last received packet. Used to detect retransmits. */
	uint8_t pid:2;
	uint8_t rfu:6;
	uint8_t rfu1;
} __packed;

/* Dynamic length radio PDU header definition. */
struct esb_radio_dynamic_pdu {
	/* Payload length. */
#if CONFIG_ESB_MAX_PAYLOAD_LENGTH > 63
	uint8_t length;
#else
	uint8_t length:6;
	uint8_t rfu0:2;
#endif /* CONFIG_ESB_MAX_PAYLOAD_LENGTH > 63 */

	/* Disable acknowledge. */
	uint8_t no_ack:1;

	/* Packet ID of the last received packet. Used to detect retransmits. */
	uint8_t pid:2;
	uint8_t rfu1:5;
} __packed;

/* Radio PDU header definition. */
union esb_radio_pdu_type {
	/* Fixed PDU header. */
	struct esb_radio_fixed_pdu fixed_pdu;

	/* Dynamic PDU header. */
	struct esb_radio_dynamic_pdu dpl_pdu;
} __packed;

/* Radio PDU definition. */
struct esb_radio_pdu {
	/* PDU header. */
	union esb_radio_pdu_type type;

	/* PDU data. */
	uint8_t data[];
} __packed;

/* Enhanced ShockBurst address.
 *
 * Enhanced ShockBurst addresses consist of a base address and a prefix
 * that is unique for each pipe. See @ref esb_addressing in the ESB user
 * guide for more information.
 */
struct esb_address {
	uint8_t base_addr_p0[4];	/* Base address for pipe 0, in big endian. */
	uint8_t base_addr_p1[4];   /* Base address for pipe 1-7, in big endian. */
	uint8_t pipe_prefixes[8];	/* Address prefix for pipe 0 to 7. */
	uint8_t num_pipes;		/* Number of pipes available. */
	uint8_t addr_length;	/* Length of the address plus the prefix. */
	uint8_t rx_pipes_enabled;	/* Bitfield for enabled pipes. */
	uint8_t rf_channel;        /* Channel to use (between 0 and 100). */
	atomic_t rf_channel_flags;	/* Flags for setting the channel. */
};

static nrfx_timer_t esb_timer = ESB_NRFX_TIMER_INSTANCE;

static bool esb_initialized;
static struct esb_config esb_cfg;
static volatile enum esb_state esb_state = ESB_STATE_IDLE;

/* Default address configuration for ESB.
 * Roughly equal to the nRF24Lxx defaults, except for the number of pipes,
 * because more pipes are supported.
 */
__ALIGN(4)
static struct esb_address esb_addr = {
	.base_addr_p0 = {0xE7, 0xE7, 0xE7, 0xE7},
	.base_addr_p1 = {0xC2, 0xC2, 0xC2, 0xC2},
	.pipe_prefixes = {0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8},
	.addr_length = 5,
	.num_pipes = CONFIG_ESB_PIPE_COUNT,
	.rf_channel = 2,
	.rx_pipes_enabled = 0xFF
};

enum {
	ERRATA_216_DISABLED,
	ERRATA_216_ENABLED,
};
static atomic_t errata_216_status = ATOMIC_INIT(ERRATA_216_DISABLED);
static uint32_t errata_216_timer_shorts;

#if ERRATA_216_PRESENT
static const struct mbox_dt_spec on_channel =
			MBOX_DT_SPEC_GET(DT_NODELABEL(cpurad_cpusys_errata216_mboxes), on_req);
static const struct mbox_dt_spec off_channel =
			MBOX_DT_SPEC_GET(DT_NODELABEL(cpurad_cpusys_errata216_mboxes), off_req);
#endif /* ERRATA_216_PRESENT */

static esb_event_handler event_handler;
static esb_ack_handler ack_handler;
static struct esb_payload *current_payload;
static struct esb_payload ack_payload;

/* FIFOs and buffers */
static struct payload_tx_fifo tx_fifo;
static struct payload_rx_fifo rx_fifo;

static uint8_t tx_payload_buffer[CONFIG_ESB_MAX_PAYLOAD_LENGTH +
				 sizeof(struct esb_radio_pdu)];
static uint8_t rx_payload_buffer[CONFIG_ESB_MAX_PAYLOAD_LENGTH +
				 sizeof(struct esb_radio_pdu)];

/* Random access buffer variables for ACK payload handling */
struct payload_wrap ack_pl_wrap[CONFIG_ESB_TX_FIFO_SIZE];
struct payload_wrap *ack_pl_wrap_pipe[CONFIG_ESB_PIPE_COUNT];

/* Run time variables */
static uint8_t pids[CONFIG_ESB_PIPE_COUNT];
static struct pipe_info rx_pipe_info[CONFIG_ESB_PIPE_COUNT];
static volatile uint32_t interrupt_flags;
static volatile uint32_t retransmits_remaining;
static volatile uint32_t last_tx_attempts;
static volatile uint32_t wait_for_ack_timeout_us;

/* pixel_slime（issue #3 定位）：PRX 收包路径诊断计数（只读；射频 ISR 单写者，
 * 用 atomic 自增防读取竞态）。启动清零、跨 reinit 累计；不参与任何控制流，
 * 仅供 esb_get_rx_stats() 读取。 */
static atomic_t rx_stat_ok = ATOMIC_INIT(0);
static atomic_t rx_stat_crc_err = ATOMIC_INIT(0);
static atomic_t rx_stat_fifo_drop = ATOMIC_INIT(0);
/* pixel_slime（task-52）：把 never-arrived 拆成"地址未命中"与"地址命中后丢弃"。
 * rx_addr_hit 在 PRX 收包完成处理时读取并清除 RADIO ADDRESS 事件（锁存事件，
 * 每帧最多计 1 次）；rx_end_events 为进入 on_radio_disabled_rx() 的次数。 */
static atomic_t rx_stat_addr_hit = ATOMIC_INIT(0);
static atomic_t rx_stat_end_events = ATOMIC_INIT(0);

static uint32_t radio_shorts_common = RADIO_SHORTS_COMMON;
static const bool fast_switching = IS_ENABLED(CONFIG_ESB_FAST_SWITCHING);

static mpsl_fem_event_t rx_event = {
	.type = MPSL_FEM_EVENT_TYPE_TIMER,
	.event.timer = {
		.p_timer_instance = ESB_NRF_TIMER_INSTANCE,
		.compare_channel_mask = (BIT(NRF_TIMER_CC_CHANNEL2) | BIT(NRF_TIMER_CC_CHANNEL3)),
		.counter_period = {
			.end = RX_RAMP_UP_TIME_US,
		},
	},
};

static mpsl_fem_event_t tx_event = {
	.type = MPSL_FEM_EVENT_TYPE_TIMER,
	.event.timer = {
		.p_timer_instance = ESB_NRF_TIMER_INSTANCE,
		.compare_channel_mask = (BIT(NRF_TIMER_CC_CHANNEL2) | BIT(NRF_TIMER_CC_CHANNEL3)),
		.counter_period = {
			.end = TX_RAMP_UP_TIME_US,
		},
	},
};

static mpsl_fem_event_t tx_time_shifted = {
	.type = MPSL_FEM_EVENT_TYPE_TIMER,
	.event.timer = {
		.p_timer_instance = ESB_NRF_TIMER_INSTANCE,
		.compare_channel_mask = (BIT(NRF_TIMER_CC_CHANNEL2) | BIT(NRF_TIMER_CC_CHANNEL3)),
	},
};

static mpsl_fem_event_t disable_event = {
	.type = MPSL_FEM_EVENT_TYPE_GENERIC,
};

/* pixel_slime（task-69）：让 FEM 时序事件跟随 esb_cfg.use_fast_ramp_up。
 *
 * 原实现中 rx_event/tx_event 的 counter_period.end 被硬编码为 normal ramp
 * （RX=124µs / TX=129µs）；只把 use_fast_ramp_up 打开（radio MODECNF0.RU=Fast，
 * 真实 ramp≈40µs）而 FEM 事件仍按 124/129µs 调度，会导致 LNA/PA 晚于 radio
 * 就绪，接收窗口前段丢失数据。
 *
 * fast 时 radio 实际 ramp≈40µs（esb.h 与 nrf/lib/fem_al/radio_def.h 均给出
 * TXEN/RXEN 130→40µs；1M TX fast 为 41µs，与 40 差 1µs，远小于 AT2401C 的
 * 3µs settle 余量），故 FEM 事件 end 取 RX/TX_FAST_RAMP_UP_TIME_US；
 * normal 时保持原值，行为与旧固件一致。
 */
static void esb_fem_ramp_events_update(void)
{
	uint16_t rx_ramp = RX_RAMP_UP_TIME_US;
	uint16_t tx_ramp = TX_RAMP_UP_TIME_US;

	if (esb_cfg.use_fast_ramp_up) {
		rx_ramp = RX_FAST_RAMP_UP_TIME_US;
		tx_ramp = TX_FAST_RAMP_UP_TIME_US;
	}

	rx_event.event.timer.counter_period.end = rx_ramp;
	tx_event.event.timer.counter_period.end = tx_ramp;
}

/* These function pointers are changed dynamically, depending on protocol
 * configuration and state. Note that they will be 0 initialized.
 */
static void (*on_radio_disabled)(void);
static void (*on_timer_compare1)(void);
static void (*update_rf_payload_format)(uint32_t payload_length);

/*  The following functions are assigned to the function pointers above. */
static void on_radio_disabled_tx_noack(void);
static void on_radio_disabled_tx(void);
static void on_radio_disabled_tx_wait_for_ack(void);
static void on_radio_disabled_rx(void);
static void on_radio_disabled_rx_ack(void);
static void on_radio_end_tx_noack(void);

/*  Function to do bytewise bit-swap on an unsigned 32-bit value */
static uint32_t bytewise_bit_swap(const uint8_t *input)
{
#if __CORTEX_M == (0x04U)
	uint32_t inp = (*(uint32_t *)input);

	return sys_cpu_to_be32((uint32_t)__RBIT(inp));
#else
	uint32_t inp = sys_cpu_to_le32(*(uint32_t *)input);

	inp = (inp & 0xF0F0F0F0) >> 4 | (inp & 0x0F0F0F0F) << 4;
	inp = (inp & 0xCCCCCCCC) >> 2 | (inp & 0x33333333) << 2;
	inp = (inp & 0xAAAAAAAA) >> 1 | (inp & 0x55555555) << 1;
	return inp;
#endif
}

/* Convert a base address from nRF24L format to nRF5 format */
static uint32_t addr_conv(const uint8_t *addr)
{
	return __REV(bytewise_bit_swap(addr));
}

static inline void apply_errata143_workaround(void)
{
	/* Workaround for Errata 143
	 * Check if the most significant bytes of address 0 (including
	 * prefix) match those of another address. It's recommended to
	 * use a unique address 0 since this will avoid the 3dBm penalty
	 * incurred from the workaround.
	 */
	uint32_t base_address_mask =
		esb_addr.addr_length == 5 ? 0xFFFF0000 : 0xFF000000;

	/* Load the two addresses before comparing them to ensure
	 * defined ordering of volatile accesses.
	 */
	uint32_t addr0 = nrf_radio_base0_get(NRF_RADIO) & base_address_mask;
	uint32_t addr1 = nrf_radio_base1_get(NRF_RADIO) & base_address_mask;

	if (addr0 == addr1) {
		uint32_t radio_prefix0 = nrf_radio_prefix0_get(NRF_RADIO);
		uint32_t radio_prefix1 = nrf_radio_prefix1_get(NRF_RADIO);

		uint8_t prefix0 = radio_prefix0 & RADIO_PREFIX0_AP0_Msk;
		uint8_t prefix1 = (radio_prefix0 & RADIO_PREFIX0_AP1_Msk) >> RADIO_PREFIX0_AP1_Pos;
		uint8_t prefix2 = (radio_prefix0 & RADIO_PREFIX0_AP2_Msk) >> RADIO_PREFIX0_AP2_Pos;
		uint8_t prefix3 = (radio_prefix0 & RADIO_PREFIX0_AP3_Msk) >> RADIO_PREFIX0_AP3_Pos;
		uint8_t prefix4 = radio_prefix1 & RADIO_PREFIX1_AP4_Msk;
		uint8_t prefix5 = (radio_prefix1 & RADIO_PREFIX1_AP5_Msk) >> RADIO_PREFIX1_AP5_Pos;
		uint8_t prefix6 = (radio_prefix1 & RADIO_PREFIX1_AP6_Msk) >> RADIO_PREFIX1_AP6_Pos;
		uint8_t prefix7 = (radio_prefix1 & RADIO_PREFIX1_AP7_Msk) >> RADIO_PREFIX1_AP7_Pos;

		if ((prefix0 == prefix1) || (prefix0 == prefix2) ||
		    (prefix0 == prefix3) || (prefix0 == prefix4) ||
		    (prefix0 == prefix5) || (prefix0 == prefix6) ||
		    (prefix0 == prefix7)) {
			/* This will cause a 3dBm sensitivity loss,
			 * avoid using such address combinations if possible.
			 */
			*(volatile uint32_t *)0x40001774 =
				((*(volatile uint32_t *)0x40001774) & 0xfffffffe) | 0x01000000;
		}
	}
}

static void errata216_on(void)
{
#if ERRATA_216_PRESENT
	if (mbox_send_dt(&on_channel, NULL) != 0) {
		LOG_ERR("Failed to enable Errata 216");
		/* Should not happen. */
		__ASSERT_NO_MSG(false);
	} else {
		atomic_set(&errata_216_status, ERRATA_216_ENABLED);
	}
#endif /* ERRATA_216_PRESENT */
}

static void errata216_off(void)
{
#if ERRATA_216_PRESENT
	if (mbox_send_dt(&off_channel, NULL) != 0) {
		LOG_ERR("Failed to disable Errata 216");
		/* Should not happen. */
		__ASSERT_NO_MSG(false);
	} else {
		atomic_set(&errata_216_status, ERRATA_216_DISABLED);
	}
#endif /* ERRATA_216_PRESENT */
}

static void esb_fem_for_tx_set(bool ack)
{
	uint32_t timer_shorts;

	timer_shorts = NRF_TIMER_SHORT_COMPARE2_STOP_MASK;

	if (ack) {
		/* In case of expecting ACK reception, clear the timer to start counting from 0
		 * on the RADIO_DISABLED event. This is needed to start external front-end module
		 * with valid timeout because radio uses DISABLED_RXEN short.
		 */
		timer_shorts |= NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK;
	}

	if (mpsl_fem_pa_configuration_set(&tx_event, &disable_event) == 0) {
		mpsl_fem_enable();
		esb_ppi_for_fem_set();
	} else {
		/* We want to start counting ACK timeout and potential packet retransmission from
		 * RADIO_DISABLED event so timer starts through EGU together with radio ramp-up,
		 * we want to stop and clear it before RADIO_DISABLED event to start it again
		 * when this event occurs. The timer value must be big enough to give us possibility
		 * to reconfigure timer shorts before timer will be cleared by them.
		 */
		uint16_t ramp_up = esb_cfg.use_fast_ramp_up ? TX_FAST_RAMP_UP_TIME_US :
							      TX_RAMP_UP_TIME_US;
		nrf_timer_cc_set(esb_timer.p_reg, NRF_TIMER_CC_CHANNEL2, ramp_up);
	}

	if (IS_ENABLED(CONFIG_ESB_NEVER_DISABLE_TX)) {
		uint32_t cc1 = nrfx_timer_capture_get(&esb_timer, NRF_TIMER_CC_CHANNEL1);
		uint32_t cc2 = nrfx_timer_capture_get(&esb_timer, NRF_TIMER_CC_CHANNEL2);

		if (cc1 > cc2) {
			timer_shorts = NRF_TIMER_SHORT_COMPARE1_STOP_MASK;
			timer_shorts |= NRF_TIMER_SHORT_COMPARE1_CLEAR_MASK;
		}
	}

	nrf_timer_shorts_set(esb_timer.p_reg, timer_shorts);
}

static void esb_fem_for_rx_set(void)
{
	if (mpsl_fem_lna_configuration_set(&rx_event, &disable_event) == 0) {
		mpsl_fem_enable();
		esb_ppi_for_fem_set();
		nrf_timer_shorts_set(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
	}
}

static void esb_fem_for_ack_rx(void)
{
	/* Timer is running and timer's shorts and PPI connections have been configured. */
	mpsl_fem_pa_configuration_clear();
	mpsl_fem_lna_configuration_set(&rx_event, &disable_event);
}

static void esb_fem_for_tx_ack(void)
{
	/* Timer is running and timer's shorts and PPI connections have been configured. */
	mpsl_fem_lna_configuration_clear();
	mpsl_fem_pa_configuration_set(&tx_event, &disable_event);
}

static void esb_fem_reset(void)
{
#if NRF_TIMER_HAS_SHUTDOWN
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_SHUTDOWN);
#else
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
#endif

	mpsl_fem_lna_configuration_clear();
	mpsl_fem_pa_configuration_clear();

	esb_ppi_for_fem_clear();

	mpsl_fem_deactivate_now(MPSL_FEM_ALL);
	mpsl_fem_disable();
}

static void esb_fem_lna_reset(void)
{
#if NRF_TIMER_HAS_SHUTDOWN
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_SHUTDOWN);
#else
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
#endif

	esb_ppi_for_fem_clear();

	mpsl_fem_lna_configuration_clear();
	mpsl_fem_disable();
}

static void esb_fem_pa_reset(void)
{
	mpsl_fem_pa_configuration_clear();

#if NRF_TIMER_HAS_SHUTDOWN
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_SHUTDOWN);
#else
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
#endif

	esb_ppi_for_fem_clear();

	mpsl_fem_disable();
}

void esb_fem_for_rx_ack(void)
{
	mpsl_fem_pa_configuration_clear();
	mpsl_fem_lna_configuration_set(&rx_event, &disable_event);

	/* The timer is running, shorts must be reconfigured because we do not want to
	 * stop timer after front-end module was triggered. Timer needs to count ACK reception
	 * timeout and potential retransmission delay. Timer cannot be stopped here because
	 * these timeout are counted since RADIO_DISABLED event.
	 */
	nrf_timer_shorts_disable(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
}

void esb_fem_for_tx_retry(void)
{
	/* The radio is ramped-up with delay set in the timer compare channel 1.
	 * Calculate the ramp-up time for external front-end module.
	 */
	tx_time_shifted.event.timer.counter_period.end =
		nrf_timer_cc_get(esb_timer.p_reg, NRF_TIMER_CC_CHANNEL1) +
		(esb_cfg.use_fast_ramp_up ? TX_FAST_RAMP_UP_TIME_US : TX_RAMP_UP_TIME_US);

	/* This starts the ESB TIMER on the radio disabled event. This connection is needed even
	 * when front-end module is not used.
	 */
	esb_ppi_for_fem_set();

	if (mpsl_fem_pa_configuration_set(&tx_time_shifted, &disable_event) == 0) {
		/* In case of retransmission timer is configured to trigger RADIO_TXEN task after
		 * retransmission timeout, but with external front-end module, it must also
		 * schedule front-end module ramp-up which occurs later. Shorts need to be
		 * reconfigured here to stop and clear the timer after front-end module will be
		 * ramped-up.
		 */
		nrf_timer_shorts_set(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
	}
}

void esb_fem_for_tx_retry_clear(void)
{
	esb_ppi_for_fem_clear();

	mpsl_fem_pa_configuration_clear();
	mpsl_fem_deactivate_now(MPSL_FEM_ALL);

	nrf_timer_shorts_disable(esb_timer.p_reg,
			(NRF_TIMER_SHORT_COMPARE2_CLEAR_MASK | NRF_TIMER_SHORT_COMPARE2_STOP_MASK));
}

static void radio_start(void)
{
	if (IS_ENABLED(ERRATA_216_PRESENT) &&
					   atomic_get(&errata_216_status) == ERRATA_216_DISABLED) {
		errata216_on();

		nrfx_timer_compare(&esb_timer, NRF_TIMER_CC_CHANNEL3,
			nrfx_timer_us_to_ticks(&esb_timer, ERRATA_216_RADIO_ENABLE_DELAY_US), true);

		errata_216_timer_shorts = esb_timer.p_reg->SHORTS;
		nrf_timer_shorts_set(esb_timer.p_reg,
						(NRF_TIMER_SHORT_COMPARE3_STOP_MASK |
						NRF_TIMER_SHORT_COMPARE3_CLEAR_MASK));
		nrfx_timer_clear(&esb_timer);
		nrf_timer_task_trigger(ESB_NRF_TIMER_INSTANCE, NRF_TIMER_TASK_START);
	} else {
		/* Event generator unit is used to start radio and protocol timer if needed. */
		nrf_egu_task_trigger(ESB_EGU, ESB_EGU_TASK);
	}
}

static void update_rf_payload_format_esb_dpl(uint32_t payload_length)
{
	nrf_radio_packet_conf_t packet_config = { 0 };

	packet_config.s0len = 0;
	packet_config.s1len = 3;

	/* Using 6 bits or 8 bits for length */
	packet_config.lflen = (CONFIG_ESB_MAX_PAYLOAD_LENGTH <= 32) ? 6 : 8;
	packet_config.whiteen = false;
	packet_config.big_endian = true;
	packet_config.balen = (esb_addr.addr_length - 1);
	packet_config.statlen = 0;
	packet_config.maxlen = CONFIG_ESB_MAX_PAYLOAD_LENGTH;
#if defined(RADIO_PCNF0_PLEN_Msk)
	if (esb_cfg.bitrate == ESB_BITRATE_2MBPS) {
		packet_config.plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
	}

#if defined(RADIO_MODE_MODE_Ble_2Mbit)
	if (esb_cfg.bitrate == ESB_BITRATE_2MBPS_BLE) {
		packet_config.plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
	}
#endif /* defined(RADIO_MODE_MODE_Ble_2Mbit) */

#if defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6)
	if (esb_cfg.bitrate == ESB_BITRATE_4MBPS) {
		packet_config.plen = NRF_RADIO_PREAMBLE_LENGTH_16BIT;
	}
#endif /* defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6) */

#endif /* defined(RADIO_PCNF0_PLEN_Msk) */

	nrf_radio_packet_configure(NRF_RADIO, &packet_config);
}

static void update_rf_payload_format_esb(uint32_t payload_length)
{
	const nrf_radio_packet_conf_t packet_config = {
		.s0len = 1,
		.lflen = 0,
		.s1len = 1,
		.whiteen = false,
		.big_endian = true,
		.balen = (esb_addr.addr_length - 1),
		.statlen = payload_length,
		.maxlen = payload_length
	};

	nrf_radio_packet_configure(NRF_RADIO, &packet_config);
}

static void update_radio_addresses(uint8_t update_mask)
{
	if ((update_mask & ADDR_UPDATE_MASK_BASE0) != 0) {
		nrf_radio_base0_set(NRF_RADIO, addr_conv(esb_addr.base_addr_p0));
	}

	if ((update_mask & ADDR_UPDATE_MASK_BASE1) != 0) {
		nrf_radio_base1_set(NRF_RADIO, addr_conv(esb_addr.base_addr_p1));
	}

	if ((update_mask & ADDR_UPDATE_MASK_PREFIX) != 0) {
		nrf_radio_prefix0_set(NRF_RADIO, bytewise_bit_swap(&esb_addr.pipe_prefixes[0]));
		nrf_radio_prefix1_set(NRF_RADIO, bytewise_bit_swap(&esb_addr.pipe_prefixes[4]));
	}

	/* Workaround for Errata 143 */
#if NRF52_ERRATA_143_ENABLE_WORKAROUND
	if (nrf52_errata_143()) {
		apply_errata143_workaround();
	}
#endif
}

#if defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX)
static nrf_radio_txpower_t dbm_to_nrf_radio_txpower(int8_t tx_power)
{
	switch (tx_power) {
#if defined(RADIO_TXPOWER_TXPOWER_Neg100dBm)
	case -100:
		return RADIO_TXPOWER_TXPOWER_Neg100dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg100dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg70dBm)
	case -70:
		return RADIO_TXPOWER_TXPOWER_Neg70dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg70dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg46dBm)
	case -46:
		return RADIO_TXPOWER_TXPOWER_Neg46dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg46dBm) */

	case -40:
		return RADIO_TXPOWER_TXPOWER_Neg40dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg30dBm)
	case -30:
		return RADIO_TXPOWER_TXPOWER_Neg30dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg30dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg28dBm)
	case -28:
		return RADIO_TXPOWER_TXPOWER_Neg28dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg28dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg22dBm)
	case -22:
		return RADIO_TXPOWER_TXPOWER_Neg22dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg22dBm) */

	case -20:
		return RADIO_TXPOWER_TXPOWER_Neg20dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg18dBm)
	case -18:
		return RADIO_TXPOWER_TXPOWER_Neg18dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg18dBm) */

	case -16:
		return RADIO_TXPOWER_TXPOWER_Neg16dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg14dBm)
	case -14:
		return RADIO_TXPOWER_TXPOWER_Neg14dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg14dBm) */

	case -12:
		return RADIO_TXPOWER_TXPOWER_Neg12dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg10dBm)
	case -10:
		return RADIO_TXPOWER_TXPOWER_Neg10dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg10dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg9dBm)
	case -9:
		return RADIO_TXPOWER_TXPOWER_Neg9dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg9dBm) */

	case -8:
		return RADIO_TXPOWER_TXPOWER_Neg8dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg7dBm)
	case -7:
		return RADIO_TXPOWER_TXPOWER_Neg7dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg7dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg6dBm)
	case -6:
		return RADIO_TXPOWER_TXPOWER_Neg6dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg6dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg5dBm)
	case -5:
		return RADIO_TXPOWER_TXPOWER_Neg5dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Neg5dBm) */

	case -4:
		return RADIO_TXPOWER_TXPOWER_Neg4dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Neg3dBm)
	case -3:
		return RADIO_TXPOWER_TXPOWER_Neg3dBm;
#endif /* defined (RADIO_TXPOWER_TXPOWER_Neg3dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg2dBm)
	case -2:
		return RADIO_TXPOWER_TXPOWER_Neg2dBm;
#endif /* defined (RADIO_TXPOWER_TXPOWER_Neg2dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Neg1dBm)
	case -1:
		return RADIO_TXPOWER_TXPOWER_Neg1dBm;
#endif /* defined (RADIO_TXPOWER_TXPOWER_Neg1dBm) */

	case 0:
		return RADIO_TXPOWER_TXPOWER_0dBm;

#if defined(RADIO_TXPOWER_TXPOWER_Pos1dBm)
	case 1:
		return RADIO_TXPOWER_TXPOWER_Pos1dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos1dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos2dBm)
	case 2:
		return RADIO_TXPOWER_TXPOWER_Pos2dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos2dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos3dBm)
	case 3:
		return RADIO_TXPOWER_TXPOWER_Pos3dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos3dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos4dBm)
	case 4:
		return RADIO_TXPOWER_TXPOWER_Pos4dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos4dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos5dBm)
	case 5:
		return RADIO_TXPOWER_TXPOWER_Pos5dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos5dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos6dBm)
	case 6:
		return RADIO_TXPOWER_TXPOWER_Pos6dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos6dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos7dBm)
	case 7:
		return RADIO_TXPOWER_TXPOWER_Pos7dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos7dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos8dBm)
	case 8:
		return RADIO_TXPOWER_TXPOWER_Pos8dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos8dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos9dBm)
	case 9:
		return RADIO_TXPOWER_TXPOWER_Pos9dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos9dBm) */

#if defined(RADIO_TXPOWER_TXPOWER_Pos10dBm)
	case 10:
		return RADIO_TXPOWER_TXPOWER_Pos10dBm;
#endif /* defined(RADIO_TXPOWER_TXPOWER_Pos10dBm) */

	default:
		printk("TX power to enumerator conversion failed, defaulting to 0 dBm\n");
		return RADIO_TXPOWER_TXPOWER_0dBm;
	}
}
#endif /* defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX) */

#if !(defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX))
static mpsl_phy_t convert_bitrate_to_mpsl_phy(enum esb_bitrate bitrate)
{
	switch (bitrate) {
	case ESB_BITRATE_1MBPS: return MPSL_PHY_NRF_1Mbit;
	case ESB_BITRATE_2MBPS: return MPSL_PHY_NRF_2Mbit;
#if defined(RADIO_MODE_MODE_Nrf_250Kbit)
	case ESB_BITRATE_250KBPS: return MPSL_PHY_NRF_250Kbit;
#endif
	case ESB_BITRATE_1MBPS_BLE: return MPSL_PHY_BLE_1M;
#if defined(RADIO_MODE_MODE_Ble_2Mbit)
	case ESB_BITRATE_2MBPS_BLE: return MPSL_PHY_BLE_2M;
#endif
#if defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6)
	case ESB_BITRATE_4MBPS: return MPSL_PHY_NRF_4Mbit_0BT6;
#endif
	default: return MPSL_PHY_NRF_1Mbit;
	}
}
#endif /* !(defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX)) */

static void update_radio_tx_power(void)
{
#if !(defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX))
	int32_t err;
	mpsl_tx_power_split_t tx_power;

	(void)mpsl_fem_tx_power_split(esb_cfg.tx_output_power, &tx_power,
				      convert_bitrate_to_mpsl_phy(esb_cfg.bitrate),
				      (RADIO_BASE_FREQUENCY + esb_addr.rf_channel), false);

	err = mpsl_fem_pa_power_control_set(tx_power.fem_pa_power_control);
	if (err) {
		/* Should not happen. */
		__ASSERT_NO_MSG(false);
	}

#ifdef NRF53_SERIES
	bool high_voltage = false;

	if (tx_power.radio_tx_power > 0) {
		high_voltage = true;
		tx_power.radio_tx_power -= NRF5340_HIGH_VOLTAGE_GAIN;
	}

	nrf_vreqctrl_radio_high_voltage_set(NRF_VREQCTRL_NS, high_voltage);
#endif /* NRF53_SERIES */

	nrf_radio_txpower_set(NRF_RADIO, tx_power.radio_tx_power);
#else
	nrf_radio_txpower_set(NRF_RADIO, dbm_to_nrf_radio_txpower(esb_cfg.tx_output_power));
#endif /* !(defined(CONFIG_SOC_SERIES_NRF54HX) || defined(CONFIG_SOC_SERIES_NRF54LX)) */
}

static bool update_radio_bitrate(void)
{
	nrf_radio_mode_set(NRF_RADIO, esb_cfg.bitrate);

	switch (esb_cfg.bitrate) {

#if defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6)
	case ESB_BITRATE_4MBPS:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_4MBPS;
		break;
#endif /* defined(RADIO_MODE_MODE_Nrf_4Mbit_0BT6) */

	case ESB_BITRATE_2MBPS:

#if defined(RADIO_MODE_MODE_Ble_2Mbit)
	case ESB_BITRATE_2MBPS_BLE:
#endif /* defined(RADIO_MODE_MODE_Ble_2Mbit) */

		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_2MBPS;
		break;

	case ESB_BITRATE_1MBPS:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_1MBPS;
		break;

#if defined(RADIO_MODE_MODE_Nrf_250Kbit)
	case ESB_BITRATE_250KBPS:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_250KBPS;
		break;
#endif /* defined(RADIO_MODE_MODE_Nrf_250Kbit) */

	case ESB_BITRATE_1MBPS_BLE:
		wait_for_ack_timeout_us = RX_ACK_TIMEOUT_US_1MBPS_BLE;
		break;

	default:
		/* Should not be reached */
		return false;
	}

	return true;
}

static bool update_radio_protocol(void)
{
	switch (esb_cfg.protocol) {
	case ESB_PROTOCOL_ESB_DPL:
		update_rf_payload_format = update_rf_payload_format_esb_dpl;
		break;

	case ESB_PROTOCOL_ESB:
		update_rf_payload_format = update_rf_payload_format_esb;
		break;

	default:
		/* Should not be reached */
		return false;
	}
	return true;
}

static bool update_radio_crc(void)
{
	switch (esb_cfg.crc) {
	case ESB_CRC_16BIT:
		nrf_radio_crcinit_set(NRF_RADIO, 0xFFFFUL); /* Initial value */
		nrf_radio_crc_configure(NRF_RADIO, ESB_CRC_16BIT, NRF_RADIO_CRC_ADDR_INCLUDE,
					0x11021UL); /* CRC poly: x^16+x^12^x^5+1 */
		break;

	case ESB_CRC_8BIT:
		nrf_radio_crcinit_set(NRF_RADIO, 0xFFUL); /* Initial value */
		nrf_radio_crc_configure(NRF_RADIO, ESB_CRC_8BIT, NRF_RADIO_CRC_ADDR_INCLUDE,
					0x107UL); /* CRC poly: x^8+x^2^x^1+1 */
		break;

	case ESB_CRC_OFF:
		nrf_radio_crcinit_set(NRF_RADIO, 0x00UL);
		nrf_radio_crc_configure(NRF_RADIO, ESB_CRC_OFF, NRF_RADIO_CRC_ADDR_INCLUDE, 0x00UL);

		break;

	default:
		return false;
	}

	return true;
}

static bool update_radio_parameters(void)
{
	bool params_valid = true;

	params_valid &= update_radio_bitrate();
	params_valid &= update_radio_protocol();
	params_valid &= update_radio_crc();
	update_rf_payload_format(esb_cfg.payload_length);
	params_valid &=
	    (esb_cfg.retransmit_delay >= RETRANSMIT_DELAY_MIN);

	return params_valid;
}

static void reset_fifos(void)
{
	tx_fifo.back = 0;
	tx_fifo.front = 0;
	tx_fifo.count = 0;

	rx_fifo.back = 0;
	rx_fifo.front = 0;
	rx_fifo.count = 0;
}

static void initialize_fifos(void)
{
	static struct esb_payload rx_payload[CONFIG_ESB_RX_FIFO_SIZE];
	static struct esb_payload tx_payload[CONFIG_ESB_TX_FIFO_SIZE];

	reset_fifos();

	for (size_t i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		tx_fifo.payload[i] = &tx_payload[i];
	}

	for (size_t i = 0; i < CONFIG_ESB_RX_FIFO_SIZE; i++) {
		rx_fifo.payload[i] = &rx_payload[i];
	}

	for (size_t i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		ack_pl_wrap[i].p_payload = &tx_payload[i];
		ack_pl_wrap[i].in_use = false;
		ack_pl_wrap[i].p_next = NULL;
	}

	for (size_t i = 0; i < CONFIG_ESB_PIPE_COUNT; i++) {
		ack_pl_wrap_pipe[i] = NULL;
	}
}

static void tx_fifo_remove_last(void)
{
	if (tx_fifo.count == 0) {
		return;
	}

	unsigned int key = irq_lock();

	tx_fifo.count--;
	if (++tx_fifo.front >= CONFIG_ESB_TX_FIFO_SIZE) {
		tx_fifo.front = 0;
	}

	irq_unlock(key);
}

/*  Function to push the content of the rx_buffer to the RX FIFO.
 *
 *  The module will point the register NRF_RADIO->PACKETPTR to a buffer for
 *  receiving packets. After receiving a packet the module will call this
 *  function to copy the received data to the RX FIFO.
 *
 *  @param  pipe Pipe number to set for the packet.
 *  @param  pid  Packet ID.
 *
 *  @retval true   Operation successful.
 *  @retval false  Operation failed.
 */
static bool rx_fifo_push_rfbuf(uint8_t pipe, uint8_t pid)
{
	struct esb_radio_pdu *rx_pdu = (struct esb_radio_pdu *)rx_payload_buffer;

	if (rx_fifo.count >= CONFIG_ESB_RX_FIFO_SIZE) {
		return false;
	}

	if (esb_cfg.protocol == ESB_PROTOCOL_ESB_DPL) {
		if (rx_pdu->type.dpl_pdu.length > CONFIG_ESB_MAX_PAYLOAD_LENGTH) {
			return false;
		}

		rx_fifo.payload[rx_fifo.back]->length = rx_pdu->type.dpl_pdu.length;
	} else if (esb_cfg.mode == ESB_MODE_PTX) {
		/* Received packet is an acknowledgment */
		rx_fifo.payload[rx_fifo.back]->length = 0;
	} else {
		rx_fifo.payload[rx_fifo.back]->length = esb_cfg.payload_length;
	}

	memcpy(rx_fifo.payload[rx_fifo.back]->data, rx_pdu->data,
	       rx_fifo.payload[rx_fifo.back]->length);

	rx_fifo.payload[rx_fifo.back]->pipe = pipe;
	rx_fifo.payload[rx_fifo.back]->rssi = nrf_radio_rssi_sample_get(NRF_RADIO);
	rx_fifo.payload[rx_fifo.back]->pid = pid;
	rx_fifo.payload[rx_fifo.back]->noack = !rx_pdu->type.dpl_pdu.no_ack;

	if (++rx_fifo.back >= CONFIG_ESB_RX_FIFO_SIZE) {
		rx_fifo.back = 0;
	}
	rx_fifo.count++;

	return true;
}

static void esb_timer_handler(nrf_timer_event_t event_type, void *context)
{
	if (nrf_timer_int_enable_check(esb_timer.p_reg, NRF_TIMER_INT_COMPARE1_MASK)) {
		nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1);
		if (on_timer_compare1 != NULL) {
			on_timer_compare1();
		}
	}

	if (IS_ENABLED(ERRATA_216_PRESENT) && event_type == NRF_TIMER_EVENT_COMPARE3) {
		nrf_timer_int_disable(esb_timer.p_reg, NRF_TIMER_INT_COMPARE3_MASK);

		if (atomic_get(&errata_216_status) == ERRATA_216_ENABLED) {
			/* This case is triggered after calling the radio_start() function */

			/* Restore timer shorts */
			nrf_timer_shorts_set(esb_timer.p_reg, errata_216_timer_shorts);

			nrf_egu_task_trigger(ESB_EGU, ESB_EGU_TASK);
		} else {
			/* This case is triggered during retransmission. */
			errata216_on();
		}
	}
}

static int sys_timer_init(void)
{
	nrfx_err_t nrfx_err;
	const nrfx_timer_config_t config = {
		.frequency = NRFX_MHZ_TO_HZ(1),
		.mode = NRF_TIMER_MODE_TIMER,
		.bit_width = NRF_TIMER_BIT_WIDTH_16,
	};

	nrfx_err = nrfx_timer_init(&esb_timer, &config, esb_timer_handler);
	if (nrfx_err != NRFX_SUCCESS) {
		LOG_ERR("Failed to initialize nrfx timer (err %d)", nrfx_err);
		return -EFAULT;
	}

	return 0;
}

static void sys_timer_deinit(void)
{
	nrfx_timer_uninit(&esb_timer);
}

static void start_tx_transaction(void)
{
	bool ack = true;
	bool is_tx_idle = false;
	struct esb_radio_pdu *pdu = (struct esb_radio_pdu *)tx_payload_buffer;
	last_tx_attempts = 1;
	/* Prepare the payload */
	current_payload = tx_fifo.payload[tx_fifo.front];

	switch (esb_cfg.protocol) {
	case ESB_PROTOCOL_ESB:
		memset(&pdu->type.fixed_pdu, 0, sizeof(pdu->type.fixed_pdu));
		update_rf_payload_format(current_payload->length);

		pdu->type.fixed_pdu.pid = current_payload->pid;

		memcpy(pdu->data, current_payload->data, current_payload->length);

		if (fast_switching) {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
			nrf_radio_int_enable(NRF_RADIO, ESB_RADIO_INT_END_MASK);
		} else {
			nrf_radio_shorts_set(NRF_RADIO,
					(radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK));
		}
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);

		/* Configure the retransmit counter */
		retransmits_remaining = esb_cfg.retransmit_count;
		on_radio_disabled = on_radio_disabled_tx;
		esb_state = ESB_STATE_PTX_TX_ACK;
		break;

	case ESB_PROTOCOL_ESB_DPL:
		memset(&pdu->type.dpl_pdu, 0, sizeof(pdu->type.dpl_pdu));
		ack = !current_payload->noack || !esb_cfg.selective_auto_ack;

		pdu->type.dpl_pdu.length = current_payload->length;
		pdu->type.dpl_pdu.pid = current_payload->pid;
		pdu->type.dpl_pdu.no_ack = current_payload->noack ? 0x00 : 0x01;

		memcpy(pdu->data, current_payload->data, current_payload->length);

		/* Handling ack if noack is set to false or if
		 * selective auto ack is turned off
		 */
		if (ack) {
			if (fast_switching) {
				nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
				nrf_radio_int_enable(NRF_RADIO, ESB_RADIO_INT_END_MASK);
			} else {
				nrf_radio_shorts_set(NRF_RADIO,
					(radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK));
			}

			/* Configure the retransmit counter */
			retransmits_remaining = esb_cfg.retransmit_count;
			on_radio_disabled = on_radio_disabled_tx;
			esb_state = ESB_STATE_PTX_TX_ACK;
			nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
		} else if (IS_ENABLED(CONFIG_ESB_NEVER_DISABLE_TX)) {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common &
					~ESB_SHORT_DISABLE_MASK);
			nrf_timer_shorts_set(esb_timer.p_reg,
					(NRF_TIMER_SHORT_COMPARE1_STOP_MASK |
					NRF_TIMER_SHORT_COMPARE1_CLEAR_MASK));

			/* Configure timer to produce an ISR after retransmit_delay */
			nrfx_timer_clear(&esb_timer);
			nrfx_timer_compare(&esb_timer, NRF_TIMER_CC_CHANNEL1,
				esb_cfg.retransmit_delay, true);

			/* Configure PPI to start the timer when transmission ends */
			esb_ppi_for_wait_for_rx_set();

			on_timer_compare1 = on_radio_end_tx_noack;
			on_radio_disabled = NULL;
			is_tx_idle = ((esb_state == ESB_STATE_PTX_TXIDLE) ||
						(esb_state == ESB_STATE_PTX_TX));
			esb_state = ESB_STATE_PTX_TX;
		} else {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common |
					     ESB_SHORT_DISABLE_MASK);

			on_radio_disabled = on_radio_disabled_tx_noack;
			esb_state = ESB_STATE_PTX_TX;
			nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
		}

		break;

	default:
		/* Should not be reached */
		break;
	}

	nrf_radio_txaddress_set(NRF_RADIO, current_payload->pipe);
	nrf_radio_rxaddresses_set(NRF_RADIO, BIT(current_payload->pipe));
	nrf_radio_frequency_set(NRF_RADIO, (RADIO_BASE_FREQUENCY + esb_addr.rf_channel));
	atomic_clear_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG);

	update_radio_tx_power();

	nrf_radio_packetptr_set(NRF_RADIO, pdu);

	NVIC_ClearPendingIRQ(ESB_RADIO_IRQ_NUMBER);
	irq_enable(ESB_RADIO_IRQ_NUMBER);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_PAYLOAD);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_event_clear(NRF_RADIO, ESB_RADIO_EVENT_END);

	/* Trigger different radio event if radio is disabled or idle */
	if (is_tx_idle) {
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_START);
	} else {
		esb_ppi_for_txrx_set(false, ack);
		esb_fem_for_tx_set(ack);

		radio_start();
	}
}

static void set_evt_interrupt(void)
{
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_task_trigger(ESB_EGU, ESB_EGU_EVT_TASK);
	} else {
		NVIC_SetPendingIRQ(ESB_EVT_IRQ_NUMBER);
	}
}

static void on_radio_end_tx_noack(void)
{
	/* Timer compare is cleared by PPI - we still need to disable Interrupt flag */
	nrf_timer_int_disable(esb_timer.p_reg,  nrf_timer_compare_int_get(NRF_TIMER_CC_CHANNEL1));
	esb_ppi_for_wait_for_rx_clear();

	interrupt_flags |= INT_TX_SUCCESS_MSK;
	tx_fifo_remove_last();

	if (tx_fifo.count == 0) {
		esb_state = ESB_STATE_PTX_TXIDLE;
		set_evt_interrupt();
	} else {
		set_evt_interrupt();
		start_tx_transaction();
	}
}

static void on_radio_disabled_tx_noack(void)
{
	esb_fem_pa_reset();
	esb_ppi_for_txrx_clear(false, false);

	interrupt_flags |= INT_TX_SUCCESS_MSK;
	tx_fifo_remove_last();

	if (tx_fifo.count == 0) {
		esb_state = ESB_STATE_IDLE;
		errata216_off();
		set_evt_interrupt();
	} else {
		set_evt_interrupt();
		start_tx_transaction();
	}
}

static void on_radio_disabled_tx(void)
{
	esb_ppi_for_txrx_clear(false, true);
	/* The timer was triggered on radio disabled event so we can clear PPI connections here. */
	esb_ppi_for_fem_clear();
	esb_fem_for_rx_ack();

	/* Remove the DISABLED -> RXEN shortcut, to make sure the radio stays
	 * disabled after the RX window
	 */
	nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);

	/* Make sure the timer is started the next time the radio is ready,
	 * and that it will disable the radio automatically if no packet is
	 * received by the time defined in wait_for_ack_timeout_us
	 */

	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
	nrfx_timer_compare(&esb_timer, NRF_TIMER_CC_CHANNEL0,
			   (wait_for_ack_timeout_us + ADDR_EVENT_LATENCY_US), false);

	uint16_t ramp_up = esb_cfg.use_fast_ramp_up ? TX_FAST_RAMP_UP_TIME_US : TX_RAMP_UP_TIME_US;
	nrfx_timer_compare(&esb_timer, NRF_TIMER_CC_CHANNEL1,
			   (esb_cfg.retransmit_delay - ramp_up), false);

	if (IS_ENABLED(ERRATA_216_PRESENT)) {
		int32_t min_time = esb_cfg.retransmit_delay - wait_for_ack_timeout_us -
							      ramp_up - ADDR_EVENT_LATENCY_US;
		if (min_time > ERRATA_216_MIN_TIME_TO_DISABLE_US) {
			uint32_t cc_value = esb_cfg.retransmit_delay - ramp_up -
								 ERRATA_216_RADIO_ENABLE_DELAY_US;
			nrfx_timer_compare(&esb_timer, NRF_TIMER_CC_CHANNEL3, cc_value, true);
		}
	}

	nrf_timer_shorts_set(esb_timer.p_reg,
		(NRF_TIMER_SHORT_COMPARE1_STOP_MASK | NRF_TIMER_SHORT_COMPARE1_CLEAR_MASK));

	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE0);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1);

	esb_ppi_for_wait_for_ack_set();
	esb_ppi_for_retransmission_clear();

	nrf_radio_event_clear(NRF_RADIO, ESB_RADIO_EVENT_END);

	if (esb_cfg.protocol == ESB_PROTOCOL_ESB) {
		update_rf_payload_format(0);
	}

	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);
	if (fast_switching) {
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
	}
	on_radio_disabled = on_radio_disabled_tx_wait_for_ack;
	esb_state = ESB_STATE_PTX_RX_ACK;
}

static void on_radio_disabled_tx_wait_for_ack(void)
{
	struct esb_radio_pdu *rx_pdu = (struct esb_radio_pdu *)rx_payload_buffer;
	/* This marks the completion of a TX_RX sequence (TX with ACK) */

	/* Make sure the timer will not deactivate the radio if a packet is
	 * received.
	 */
	esb_ppi_for_wait_for_ack_clear();

	/* Just clear LNA configuration and disable front-end module. */
	mpsl_fem_lna_configuration_clear();
	mpsl_fem_disable();

	/* If the radio has received a packet and the CRC status is OK */
	if (nrf_radio_event_check(NRF_RADIO, ESB_RADIO_EVENT_END) &&
	    nrf_radio_crc_status_check(NRF_RADIO)) {
		interrupt_flags |= INT_TX_SUCCESS_MSK;
		last_tx_attempts = esb_cfg.retransmit_count - retransmits_remaining + 1;

		tx_fifo_remove_last();

		if ((esb_cfg.protocol != ESB_PROTOCOL_ESB) && (rx_pdu->type.dpl_pdu.length > 0)) {
			if (rx_fifo_push_rfbuf(
				nrf_radio_txaddress_get(NRF_RADIO), rx_pdu->type.dpl_pdu.pid)) {
				interrupt_flags |= INT_RX_DATA_RECEIVED_MSK;
			}
		}

		if ((tx_fifo.count == 0) || (esb_cfg.tx_mode == ESB_TXMODE_MANUAL)) {
			esb_state = ESB_STATE_IDLE;
			errata216_off();
			set_evt_interrupt();
		} else {
			set_evt_interrupt();
			start_tx_transaction();
		}
	} else {
		if (retransmits_remaining-- == 0) {
#if NRF_TIMER_HAS_SHUTDOWN
			nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_SHUTDOWN);
#else
			nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
			nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
#endif

			/* All retransmits are expended, and the TX operation is
			 * suspended
			 */
			last_tx_attempts = esb_cfg.retransmit_count + 1;
			interrupt_flags |= INT_TX_FAILED_MSK;

			esb_state = ESB_STATE_IDLE;
			errata216_off();
			set_evt_interrupt();
		} else {
			bool radio_started = true;

			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);

			/* There are still more retransmits left, TX mode should
			 * be entered again as soon as the system timer reaches
			 * CC[1].
			 */
			if (fast_switching) {
				nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
			} else {
				nrf_radio_shorts_set(NRF_RADIO,
					(radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK));
			}
			update_rf_payload_format(current_payload->length);

			nrf_radio_packetptr_set(NRF_RADIO, tx_payload_buffer);

			on_radio_disabled = on_radio_disabled_tx;
			esb_state = ESB_STATE_PTX_TX_ACK;

			update_radio_tx_power();

			/* Transmission is armed on TIMER's CC1. */
			esb_fem_for_tx_retry();
			esb_ppi_for_retransmission_set();

			/* Check if PPI worked. If not we are to late with retransmission but it is
			 * ok to start retransmission here.
			 */
			if (nrf_timer_event_check(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1)) {
				radio_started =
					(nrf_radio_state_get(NRF_RADIO) == NRF_RADIO_STATE_TXRU) ||
					(nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_READY));
			} else {
				/* Resume timer in case of CRC errors. */
				nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_START);
			}

			if (!radio_started) {
				/* Clear retransmission configuration. */
				esb_fem_for_tx_retry_clear();
				esb_ppi_for_retransmission_clear();

				/* Start radio here. */
				esb_ppi_for_txrx_set(false, true);
				esb_fem_for_tx_set(true);

				radio_start();
			} else if (IS_ENABLED(ERRATA_216_PRESENT)) {
				uint16_t ramp_up = esb_cfg.use_fast_ramp_up ?
						       TX_FAST_RAMP_UP_TIME_US : TX_RAMP_UP_TIME_US;
				int32_t min_time = esb_cfg.retransmit_delay - ramp_up -
						    wait_for_ack_timeout_us - ADDR_EVENT_LATENCY_US;
				if (min_time > ERRATA_216_MIN_TIME_TO_DISABLE_US) {
					errata216_off();
				}
			}
		}
	}
}

static inline uint32_t prx_rx_shorts(void)
{
#if defined(RADIO_SHORTS_RXREADY_START_Msk)
	if (esb_cfg.use_fast_ramp_up && !fast_switching && ack_handler != NULL) {
		/* Defer TXREADY->START until on_radio_disabled_rx() finishes building the ACK PDU;
		 * keep DISABLED->TXEN in hardware so radio TX ramp and FEM PA timer start together.
		 */
		return (radio_shorts_common & ~NRF_RADIO_SHORT_READY_START_MASK) |
		       NRF_RADIO_SHORT_RXREADY_START_MASK |
		       NRF_RADIO_SHORT_DISABLED_TXEN_MASK;
	}
#endif
	return radio_shorts_common | NRF_RADIO_SHORT_DISABLED_TXEN_MASK;
}

static inline uint32_t prx_tx_ack_shorts(void)
{
#if defined(RADIO_SHORTS_TXREADY_START_Msk)
	if (esb_cfg.use_fast_ramp_up && !fast_switching && ack_handler != NULL) {
		/* Defer RXREADY->START until on_radio_disabled_rx_ack() restores rx_payload_buffer. */
		return (radio_shorts_common & ~NRF_RADIO_SHORT_READY_START_MASK) |
		       NRF_RADIO_SHORT_TXREADY_START_MASK |
		       NRF_RADIO_SHORT_DISABLED_RXEN_MASK;
	}
#endif
	return radio_shorts_common | NRF_RADIO_SHORT_DISABLED_RXEN_MASK;
}

static void clear_events_restart_rx(void)
{
	esb_fem_lna_reset();
	esb_ppi_for_txrx_clear(true, false);

#if defined(RADIO_SHORTS_RXREADY_START_Msk)
	nrf_radio_shorts_set(NRF_RADIO,
		(radio_shorts_common & ~NRF_RADIO_SHORT_READY_START_MASK));
#else
	nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
#endif

	update_rf_payload_format(esb_cfg.payload_length);

	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

	while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		/* wait for register to settle */
	}

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	nrf_radio_shorts_set(NRF_RADIO, prx_rx_shorts());

	esb_ppi_for_txrx_set(true, false);
	esb_fem_for_rx_set();

	radio_start();
}

static void on_radio_disabled_rx_dpl(bool retransmit_payload,
				     struct pipe_info *pipe_info)
{
	bool has_ack_payload = false;
	struct esb_radio_pdu *tx_pdu = (struct esb_radio_pdu *)tx_payload_buffer;
	struct esb_radio_pdu *rx_pdu = (struct esb_radio_pdu *)rx_payload_buffer;

	uint32_t pipe = nrf_radio_rxmatch_get(NRF_RADIO);

	if(ack_handler != 0) {
		ack_handler(rx_pdu->data, rx_pdu->type.dpl_pdu.length, pipe, &ack_payload, &has_ack_payload);
		if(has_ack_payload) {
			current_payload = &ack_payload;
			pipe_info->ack_payload = true;
			update_rf_payload_format(current_payload->length);

			tx_pdu->type.dpl_pdu.length = current_payload->length;
			memcpy(tx_pdu->data, current_payload->data, current_payload->length);
			has_ack_payload = true;
		}
	} else if (atomic_get(&tx_fifo.count) > 0 && ack_pl_wrap_pipe[pipe] != NULL) {
		current_payload = ack_pl_wrap_pipe[pipe]->p_payload;

		/* Pipe stays in ACK with payload until TX FIFO is empty */
		/* Do not report TX success on first ack payload or retransmit */
		if (pipe_info->ack_payload == true && !retransmit_payload) {
			ack_pl_wrap_pipe[pipe]->in_use = false;
			ack_pl_wrap_pipe[pipe] = ack_pl_wrap_pipe[pipe]->p_next;
			tx_fifo.count--;
			if (tx_fifo.count > 0 && ack_pl_wrap_pipe[pipe] != NULL) {
				current_payload = ack_pl_wrap_pipe[pipe]->p_payload;
			} else {
				current_payload = 0;
			}

			/* ACK payloads also require TX_DS */
			/* (page 40 of the 'nRF24LE1_Product_Specification_rev1_6.pdf') */
			interrupt_flags |= INT_TX_SUCCESS_MSK;
		}

		if (current_payload != 0) {
			pipe_info->ack_payload = true;
			update_rf_payload_format(current_payload->length);

			tx_pdu->type.dpl_pdu.length = current_payload->length;
			memcpy(tx_pdu->data, current_payload->data, current_payload->length);
			has_ack_payload = true;
		}
	}
	if(!has_ack_payload) {
		pipe_info->ack_payload = false;
		update_rf_payload_format(0);
		tx_pdu->type.dpl_pdu.length = 0;
	}

	tx_pdu->type.dpl_pdu.pid = rx_pdu->type.dpl_pdu.pid;
	tx_pdu->type.dpl_pdu.no_ack = rx_pdu->type.dpl_pdu.no_ack;
}

static void on_radio_disabled_rx(void)
{
	bool retransmit_payload = false;
	bool send_rx_event = true;
	struct pipe_info *pipe_info;
	struct esb_radio_pdu *rx_pdu = (struct esb_radio_pdu *)rx_payload_buffer;
	struct esb_radio_pdu *tx_pdu = (struct esb_radio_pdu *)tx_payload_buffer;

	/* pixel_slime（task-52）：每帧收包流程完成 1 次（进入本 handler 即计数）。 */
	atomic_inc(&rx_stat_end_events);

	/* pixel_slime：ADDRESS 事件是锁存型；SDK 只在 esb_start_rx()/PTX 起始处清，
	 * 连续 PRX 收包期间不会清。这里读到即说明本帧前导+地址匹配成功，随即清除，
	 * 使下一帧重新锁存。清除不影响 SDK 逻辑（ADDRESS 只驱动 RSSISTART short，
	 * 触发已在事件置位时完成；SDK 也不读该事件）。 */
	if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
		atomic_inc(&rx_stat_addr_hit);
	}

	if (!nrf_radio_crc_status_check(NRF_RADIO)) {
		/* pixel_slime：收到但 CRC 错误（地址已匹配才走到这里）→ 只计数 */
		atomic_inc(&rx_stat_crc_err);
		clear_events_restart_rx();
		return;
	}

	if (rx_fifo.count >= CONFIG_ESB_RX_FIFO_SIZE) {
		/* pixel_slime：RX FIFO 满，在 ACK 决策之前丢弃 → 只计数 */
		atomic_inc(&rx_stat_fifo_drop);
		clear_events_restart_rx();
		return;
	}

	/* pixel_slime：CRC 正确且未被 FIFO 满丢弃（含重复重传包）→ 只计数 */
	atomic_inc(&rx_stat_ok);

	pipe_info = &rx_pipe_info[nrf_radio_rxmatch_get(NRF_RADIO)];

	if ((nrf_radio_rxcrc_get(NRF_RADIO) == pipe_info->crc) &&
	    (rx_pdu->type.dpl_pdu.pid) == pipe_info->pid) {
		retransmit_payload = true;
		send_rx_event = false;
	}

	pipe_info->pid = rx_pdu->type.dpl_pdu.pid;
	pipe_info->crc = nrf_radio_rxcrc_get(NRF_RADIO);

	/* Check if an ack should be sent */
	if ((esb_cfg.selective_auto_ack == false) || rx_pdu->type.dpl_pdu.no_ack) {
		esb_fem_for_tx_ack();

		switch (esb_cfg.protocol) {
		case ESB_PROTOCOL_ESB_DPL:
			on_radio_disabled_rx_dpl(retransmit_payload, pipe_info);
			break;

		case ESB_PROTOCOL_ESB:
			update_rf_payload_format(0);

			tx_pdu->type.fixed_pdu.pid = rx_pdu->type.fixed_pdu.pid;
			tx_pdu->type.fixed_pdu.rfu1 = 0;

			break;
		}

		esb_state = ESB_STATE_PRX_SEND_ACK;

		update_radio_tx_power();

		nrf_radio_txaddress_set(NRF_RADIO, nrf_radio_rxmatch_get(NRF_RADIO));
		nrf_radio_packetptr_set(NRF_RADIO, tx_pdu);

		if (fast_switching) {
			nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
			nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_TXEN);
		} else {
			nrf_radio_shorts_set(NRF_RADIO, prx_tx_ack_shorts());
#if defined(RADIO_SHORTS_TXREADY_START_Msk)
			if (esb_cfg.use_fast_ramp_up && ack_handler != NULL) {
				(void)NRF_RADIO->SHORTS;
				if (nrf_radio_state_get(NRF_RADIO) == NRF_RADIO_STATE_TXIDLE) {
					nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_START);
				}
			}
#endif
		}

		on_radio_disabled = on_radio_disabled_rx_ack;
	} else {
		clear_events_restart_rx();
	}

	if (send_rx_event) {
		/* Push the new packet to the RX buffer and trigger a received
		 * event if the operation was
		 * successful.
		 */
		if (rx_fifo_push_rfbuf(nrf_radio_rxmatch_get(NRF_RADIO), pipe_info->pid)) {
			interrupt_flags |= INT_RX_DATA_RECEIVED_MSK;
			set_evt_interrupt();
		}
	}
}

static void on_radio_disabled_rx_ack(void)
{
	esb_fem_for_ack_rx();

	update_rf_payload_format(esb_cfg.payload_length);

	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);
	if (fast_switching) {
		nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
	} else {
		nrf_radio_shorts_set(NRF_RADIO, prx_rx_shorts());
#if defined(RADIO_SHORTS_RXREADY_START_Msk)
		if (esb_cfg.use_fast_ramp_up && ack_handler != NULL) {
			(void)NRF_RADIO->SHORTS;
			if (nrf_radio_state_get(NRF_RADIO) == NRF_RADIO_STATE_RXIDLE) {
				nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_START);
			}
		}
#endif
	}
	on_radio_disabled = on_radio_disabled_rx;

	esb_state = ESB_STATE_PRX;
}

static void fast_switchinng_set_channel(uint8_t channel)
{
	*(volatile uint32_t *)((uint8_t *)(NRF_RADIO) +  0x70C) &= ~(1 << 31);
	nrf_radio_frequency_set(NRF_RADIO, (RADIO_BASE_FREQUENCY + channel));
	*(volatile uint32_t *)((uint8_t *)(NRF_RADIO) +  0x07C) = 1;
}

/* Retrieve interrupt flags and reset them.
 *
 * @param[out] interrupts	Interrupt flags.
 */
static void get_and_clear_irqs(uint32_t *interrupts)
{
	__ASSERT_NO_MSG(interrupts != NULL);

	unsigned int key = irq_lock();

	*interrupts = interrupt_flags;
	interrupt_flags = 0;

	irq_unlock(key);
}

static void radio_irq_handler(void)
{
	if (nrf_radio_int_enable_check(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK) &&
	    nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
		/* Call the correct on_radio_disable function, depending on the
		 * current protocol state.
		 */
		if (on_radio_disabled) {
			on_radio_disabled();
		}
	}

	if (nrf_radio_int_enable_check(NRF_RADIO, ESB_RADIO_INT_END_MASK) &&
	    nrf_radio_event_check(NRF_RADIO, ESB_RADIO_EVENT_END)) {
		/* The PHYEND event is called when fast switching is enabled
		 * instead of the DISABLE event.
		 * This event is handled in the analogous way to the disable event.
		 */
		if (on_radio_disabled) {
			on_radio_disabled();
		}
		nrf_radio_event_clear(NRF_RADIO, ESB_RADIO_EVENT_END);
	}

#if defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING)
	if (nrf_radio_int_enable_check(NRF_RADIO, NRF_RADIO_INT_RXREADY_MASK) &&
	    nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_RXREADY)) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_RXREADY);
		if (atomic_test_and_clear_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG)) {
			fast_switchinng_set_channel(esb_addr.rf_channel);
		}
	}
#endif /* defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING) */
}

static void esb_evt_irq_handler(void)
{
	uint32_t interrupts;
	struct esb_evt event;

	event.tx_attempts = last_tx_attempts;

	get_and_clear_irqs(&interrupts);
	if (event_handler != NULL) {
		if (interrupts & INT_TX_SUCCESS_MSK) {
			event.evt_id = ESB_EVENT_TX_SUCCESS;
			event_handler(&event);
		}
		if (interrupts & INT_TX_FAILED_MSK) {
			event.evt_id = ESB_EVENT_TX_FAILED;
			event_handler(&event);
		}
		if (interrupts & INT_RX_DATA_RECEIVED_MSK) {
			event.evt_id = ESB_EVENT_RX_RECEIVED;
			event_handler(&event);
		}
	}
}

#if IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS)

static void radio_dynamic_irq_handler(const void *args)
{
	ARG_UNUSED(args);
	radio_irq_handler();
	ISR_DIRECT_PM();
}

static void evt_dynamic_irq_handler(const void *args)
{
	ARG_UNUSED(args);
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_event_clear(ESB_EGU, ESB_EGU_EVT_EVENT);
	}
	esb_evt_irq_handler();
	ISR_DIRECT_PM();
}

static void timer_dynamic_irq_handler(const void *args)
{
	ARG_UNUSED(args);
	ESB_TIMER_IRQ_HANDLER();
	ISR_DIRECT_PM();
}

#else /* !IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

ISR_DIRECT_DECLARE(esb_radio_direct_irq_handler)
{
	radio_irq_handler();

	ISR_DIRECT_PM();

	return 1;
}

ISR_DIRECT_DECLARE(esb_evt_direct_irq_handler)
{
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_event_clear(ESB_EGU, ESB_EGU_EVT_EVENT);
	}

	esb_evt_irq_handler();

	ISR_DIRECT_PM();

	return 1;
}

ISR_DIRECT_DECLARE(ESB_SYS_TIMER_IRQHandler)
{
	ISR_DIRECT_PM();

	return 1;
}

#endif /* IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

static void esb_irq_disable(void)
{
	irq_disable(ESB_RADIO_IRQ_NUMBER);
	irq_disable(ESB_EVT_IRQ_NUMBER);
	irq_disable(ESB_TIMER_IRQ);
}

int esb_init(const struct esb_config *config)
{
	int err;

	if (!config) {
		return -EINVAL;
	}

	if (esb_initialized) {
		esb_disable();
	}

	event_handler = config->event_handler;
	ack_handler = config->ack_handler;

	memcpy(&esb_cfg, config, sizeof(esb_cfg));

	if (fast_switching) {
		if (!esb_cfg.use_fast_ramp_up) {
			return -EINVAL;
		}
	}

	interrupt_flags = 0;

	memset(rx_pipe_info, 0, sizeof(rx_pipe_info));
	memset(pids, 0, sizeof(pids));

	update_radio_parameters();

	/* Configure radio address registers according to ESB default values */
	nrf_radio_base0_set(NRF_RADIO, 0xE7E7E7E7);
	nrf_radio_base1_set(NRF_RADIO, 0x43434343);
	nrf_radio_prefix0_set(NRF_RADIO, 0x23C343E7);
	nrf_radio_prefix1_set(NRF_RADIO, 0x13E363A3);

	initialize_fifos();

	err = sys_timer_init();
	if (err) {
		LOG_ERR("Failed to initialize ESB system timer");
		return err;
	}

	err = esb_ppi_init();
	if (err) {
		LOG_ERR("Failed to initialize PPI");
		return err;
	}

	disable_event.event.generic.event = esb_ppi_radio_disabled_get();

	nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, esb_cfg.use_fast_ramp_up);

	/* pixel_slime（task-69）：FEM 时序事件必须与上面设置的硬件 ramp 模式一致
	 * （fast RU=1 时 radio 真实 ramp≈40µs），否则 LNA/PA 会晚于 radio 就绪。 */
	esb_fem_ramp_events_update();

#if defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING)
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_RXREADY_MASK);
#endif /* defined(CONFIG_ESB_FAST_CHANNEL_SWITCHING) */

#if IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS)

	/* Ensure IRQs are disabled before attaching. */
	esb_irq_disable();

	ARM_IRQ_DIRECT_DYNAMIC_CONNECT(ESB_RADIO_IRQ_NUMBER, CONFIG_ESB_RADIO_IRQ_PRIORITY,
				       0, reschedule);
	ARM_IRQ_DIRECT_DYNAMIC_CONNECT(ESB_EVT_IRQ_NUMBER, CONFIG_ESB_EVENT_IRQ_PRIORITY,
				       0, reschedule);
	ARM_IRQ_DIRECT_DYNAMIC_CONNECT(ESB_TIMER_IRQ, CONFIG_ESB_EVENT_IRQ_PRIORITY,
				       0, reschedule);

	irq_connect_dynamic(ESB_RADIO_IRQ_NUMBER, CONFIG_ESB_RADIO_IRQ_PRIORITY,
			    radio_dynamic_irq_handler, NULL, 0);
	irq_connect_dynamic(ESB_EVT_IRQ_NUMBER, CONFIG_ESB_EVENT_IRQ_PRIORITY,
			    evt_dynamic_irq_handler, NULL, 0);
	irq_connect_dynamic(ESB_TIMER_IRQ, CONFIG_ESB_EVENT_IRQ_PRIORITY,
			    timer_dynamic_irq_handler, NULL, 0);

#else /* !IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

	IRQ_DIRECT_CONNECT(ESB_RADIO_IRQ_NUMBER, CONFIG_ESB_RADIO_IRQ_PRIORITY,
			   esb_radio_direct_irq_handler, 0);
	IRQ_DIRECT_CONNECT(ESB_EVT_IRQ_NUMBER, CONFIG_ESB_EVENT_IRQ_PRIORITY,
			   esb_evt_direct_irq_handler, 0);
	IRQ_DIRECT_CONNECT(ESB_TIMER_IRQ, CONFIG_ESB_EVENT_IRQ_PRIORITY,
			   ESB_TIMER_IRQ_HANDLER, 0);

#endif /* IS_ENABLED(CONFIG_ESB_DYNAMIC_INTERRUPTS) */

	irq_enable(ESB_RADIO_IRQ_NUMBER);
	irq_enable(ESB_EVT_IRQ_NUMBER);
	if (IS_ENABLED(ESB_EVT_USING_EGU)) {
		nrf_egu_int_enable(ESB_EGU, ESB_EGU_EVT_INT);
	}
	irq_enable(ESB_TIMER_IRQ);

	esb_state = ESB_STATE_IDLE;
	esb_initialized = true;

	if (nrf52_errata_182()) {
		/* Check if the device is an nRF52832 Rev. 2. */
		/* Workaround for nRF52832 rev 2 errata 182 */
		*(volatile uint32_t *)0x4000173C |= (1 << 10);
	}

#if defined(CONFIG_SOC_SERIES_NRF54HX)
	/* Apply HMPAN-102 workaround for nRF54H series */
	*(volatile uint32_t *)0x5302C7E4 =
				(((*((volatile uint32_t *)0x5302C7E4)) & 0xFF000FFF) | 0x0012C000);

	/* Apply HMPAN-18 workaround for nRF54H series - load trim values*/
	if (*(volatile uint32_t *) 0x0FFFE458 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C734 = *(volatile uint32_t *) 0x0FFFE458;
	}

	if (*(volatile uint32_t *) 0x0FFFE45C != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C738 = *(volatile uint32_t *) 0x0FFFE45C;
	}

	if (*(volatile uint32_t *) 0x0FFFE460 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C73C = *(volatile uint32_t *) 0x0FFFE460;
	}

	if (*(volatile uint32_t *) 0x0FFFE464 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C740 = *(volatile uint32_t *) 0x0FFFE464;
	}

	if (*(volatile uint32_t *) 0x0FFFE468 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C74C = *(volatile uint32_t *) 0x0FFFE468;
	}

	if (*(volatile uint32_t *) 0x0FFFE46C != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C7D8 = *(volatile uint32_t *) 0x0FFFE46C;
	}

	if (*(volatile uint32_t *) 0x0FFFE470 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C840 = *(volatile uint32_t *) 0x0FFFE470;
	}

	if (*(volatile uint32_t *) 0x0FFFE474 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C844 = *(volatile uint32_t *) 0x0FFFE474;
	}

	if (*(volatile uint32_t *) 0x0FFFE478 != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C848 = *(volatile uint32_t *) 0x0FFFE478;
	}

	if (*(volatile uint32_t *) 0x0FFFE47C != TRIM_VALUE_EMPTY) {
		*(volatile uint32_t *) 0x5302C84C = *(volatile uint32_t *) 0x0FFFE47C;
	}

	/* Apply HMPAN-103 workaround for nRF54H series*/
	if ((*(volatile uint32_t *) 0x5302C8A0 == 0x80000000) ||
		(*(volatile uint32_t *) 0x5302C8A0 == 0x0058120E)) {
		*(volatile uint32_t *) 0x5302C8A0 = 0x0058090E;
	}

	*(volatile uint32_t *) 0x5302C8A4 = 0x00F8AA5F;
	*(volatile uint32_t *) 0x5302C7AC = 0x8672827A;
	*(volatile uint32_t *) 0x5302C7B0 = 0x7E768672;
	*(volatile uint32_t *) 0x5302C7B4 = 0x0406007E;
#endif /* (CONFIG_SOC_SERIES_NRF54HX) */

	return 0;
}

int esb_suspend(void)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	/*  Clear PPI */
	esb_ppi_disable_all();

	esb_state = ESB_STATE_IDLE;
	errata216_off();

	return 0;
}

void esb_disable(void)
{
	on_radio_disabled = NULL;

	esb_irq_disable();

	nrf_radio_shorts_disable(NRF_RADIO, 0xFFFFFFFF);
	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

	while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		/* wait for register to settle */
	}

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	esb_ppi_disable_all();
	esb_fem_reset();

	sys_timer_deinit();
	esb_ppi_deinit();

	/* Radio ramp-up time to default mode */
	nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, false);

	esb_state = ESB_STATE_IDLE;
	errata216_off();
	esb_initialized = false;

	reset_fifos();

	memset(rx_pipe_info, 0, sizeof(rx_pipe_info));
	memset(pids, 0, sizeof(pids));
}

bool esb_is_idle(void)
{
	return (esb_state == ESB_STATE_IDLE);
}

/* pixel_slime（issue #4）：内部状态机只读访问器，供应用层 wedge 现场诊断使用
 * （应用层原来的 "esb_state" 是它自己的链路状态，不是 SDK 协议状态机，曾导致误判）。 */
int esb_get_state(void)
{
	if (!esb_initialized) {
		return -1;
	}

	return (int)esb_state;
}

const char *esb_get_state_name(void)
{
	if (!esb_initialized) {
		return "uninitialized";
	}

	switch (esb_state) {
	case ESB_STATE_IDLE:
		return "IDLE";
	case ESB_STATE_PTX_TX:
		return "PTX_TX";
	case ESB_STATE_PTX_TX_ACK:
		return "PTX_TX_ACK";
	case ESB_STATE_PTX_RX_ACK:
		return "PTX_RX_ACK";
	case ESB_STATE_PRX:
		return "PRX";
	case ESB_STATE_PRX_SEND_ACK:
		return "PRX_SEND_ACK";
	case ESB_STATE_PTX_TXIDLE:
		return "PTX_TXIDLE";
	default:
		return "UNKNOWN";
	}
}

/* pixel_slime（issue #4）：ESB 系统定时器原始诊断（nRF54L15 TIMER 无 RUN/STATUS 寄存器，
 * 定时器运行状态用 INTEN/SHORTS/CC 与 COMPARE0 挂起事件间接判断）。
 * 注意：旧款 TIMER（如 nRF52 系列）没有 INTEN 寄存器，只有 INTENSET/INTENCLR，故 INTEN
 * 值由 nrf_timer_int_enable_check() 逐位组合（位定义与 INTEN 一致），保证跨系列可编译。 */
void esb_get_timer_diag(uint32_t *inten, uint32_t *shorts, uint32_t *cc0, uint32_t *cc1,
			bool *compare0_pending)
{
	if (inten != NULL) {
		uint32_t inten_val = 0U;

		if (nrf_timer_int_enable_check(esb_timer.p_reg,
					       NRF_TIMER_INT_COMPARE0_MASK) != 0U) {
			inten_val |= NRF_TIMER_INT_COMPARE0_MASK;
		}
		if (nrf_timer_int_enable_check(esb_timer.p_reg,
					       NRF_TIMER_INT_COMPARE1_MASK) != 0U) {
			inten_val |= NRF_TIMER_INT_COMPARE1_MASK;
		}
		if (nrf_timer_int_enable_check(esb_timer.p_reg,
					       NRF_TIMER_INT_COMPARE3_MASK) != 0U) {
			inten_val |= NRF_TIMER_INT_COMPARE3_MASK;
		}
		*inten = inten_val;
	}
	if (shorts != NULL) {
		*shorts = esb_timer.p_reg->SHORTS;
	}
	if (cc0 != NULL) {
		*cc0 = esb_timer.p_reg->CC[NRF_TIMER_CC_CHANNEL0];
	}
	if (cc1 != NULL) {
		*cc1 = esb_timer.p_reg->CC[NRF_TIMER_CC_CHANNEL1];
	}
	if (compare0_pending != NULL) {
		*compare0_pending =
			nrf_timer_event_check(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE0);
	}
}

static struct payload_wrap *find_free_payload_cont(void)
{
	for (int i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		if (!ack_pl_wrap[i].in_use) {
			return &ack_pl_wrap[i];
		}
	}

	return 0;
}

int esb_write_payload(const struct esb_payload *payload)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	if (payload == NULL) {
		return -EINVAL;
	}

	if ((payload->length == 0) || (payload->length > CONFIG_ESB_MAX_PAYLOAD_LENGTH) ||
	    ((esb_cfg.protocol == ESB_PROTOCOL_ESB) &&
	     (payload->length > esb_cfg.payload_length))) {
		return -EMSGSIZE;
	}

	if (tx_fifo.count >= CONFIG_ESB_TX_FIFO_SIZE) {
		return -ENOMEM;
	}

	if (payload->pipe >= CONFIG_ESB_PIPE_COUNT) {
		return -EINVAL;
	}

	unsigned int key = irq_lock();

	if (esb_cfg.mode == ESB_MODE_PTX) {
		memcpy(tx_fifo.payload[tx_fifo.back], payload, sizeof(struct esb_payload));

		pids[payload->pipe] = (pids[payload->pipe] + 1) % (PID_MAX + 1);
		tx_fifo.payload[tx_fifo.back]->pid = pids[payload->pipe];

		if (++tx_fifo.back >= CONFIG_ESB_TX_FIFO_SIZE) {
			tx_fifo.back = 0;
		}
		atomic_inc(&tx_fifo.count);
	} else if(ack_handler != 0) {
		// Only use this system if we don't have a custom ack handler
		struct payload_wrap *new_ack_payload = find_free_payload_cont();

		if (new_ack_payload != 0) {
			new_ack_payload->in_use = true;
			new_ack_payload->p_next = NULL;
			memcpy(new_ack_payload->p_payload, payload, sizeof(struct esb_payload));

			pids[payload->pipe] = (pids[payload->pipe] + 1) % (PID_MAX + 1);
			new_ack_payload->p_payload->pid = pids[payload->pipe];

			if (ack_pl_wrap_pipe[payload->pipe] == NULL) {
				ack_pl_wrap_pipe[payload->pipe] = new_ack_payload;
			} else {
				struct payload_wrap *pl = ack_pl_wrap_pipe[payload->pipe];

				while (pl->p_next != NULL) {
					pl = (struct payload_wrap *)pl->p_next;
				}
				pl->p_next = (struct payload_wrap *)new_ack_payload;
			}
			tx_fifo.count++;
		}
	}

	irq_unlock(key);

	if (esb_cfg.mode == ESB_MODE_PTX &&
	    esb_cfg.tx_mode == ESB_TXMODE_AUTO &&
	    (esb_state == ESB_STATE_IDLE ||
	     (IS_ENABLED(CONFIG_ESB_NEVER_DISABLE_TX) ?
	      esb_state == ESB_STATE_PTX_TXIDLE : 0))) {
		start_tx_transaction();
	}

	return 0;
}

int esb_read_rx_payload(struct esb_payload *payload)
{
	if (!esb_initialized) {
		return -EACCES;
	}
	if (payload == NULL) {
		return -EINVAL;
	}

	if (rx_fifo.count == 0) {
		return -ENODATA;
	}

	unsigned int key = irq_lock();

	payload->length = rx_fifo.payload[rx_fifo.front]->length;
	payload->pipe = rx_fifo.payload[rx_fifo.front]->pipe;
	payload->rssi = rx_fifo.payload[rx_fifo.front]->rssi;
	payload->pid = rx_fifo.payload[rx_fifo.front]->pid;
	payload->noack = rx_fifo.payload[rx_fifo.front]->noack;
	memcpy(payload->data, rx_fifo.payload[rx_fifo.front]->data,
	       payload->length);

	if (++rx_fifo.front >= CONFIG_ESB_RX_FIFO_SIZE) {
		rx_fifo.front = 0;
	}

	rx_fifo.count--;

	irq_unlock(key);

	return 0;
}

int esb_start_tx(void)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	if (tx_fifo.count == 0) {
		return -ENODATA;
	}

	start_tx_transaction();

	return 0;
}

/* pixel_slime（issue #4）：PTX 发射中途卡死的轻量恢复（由 esb_recover_wedged_radio 调用）。
 *
 * 现场：radio 停在 TxRu/Tx、SDK 状态非 IDLE、TX 队列满；原实现只处理
 * ESB_STATE_PTX_RX_ACK，因此 100% 返回 -EINVAL。
 *
 * 设计取舍：不交给当前状态的 on_radio_disabled 处理强制 DISABLE 事件——
 *   - PTX_TX(noack) 的 handler 会把可能未发出的包当 TX_SUCCESS 弹出（假成功）；
 *   - PTX_TX_ACK 的 handler 会转入 RX-ACK 等待，但 radio 已不会再被 RXEN，状态机
 *     会永久停在 PTX_RX_ACK（轻量恢复反而失败）；
 *   - END(CRC) 事件可能并发置位，handler 可能把半包/陈旧 CRC 判成 ACK 成功。
 * 因此在屏蔽 radio 中断后完成全部清理，确定性地把模块置回 IDLE 并置 INT_TX_FAILED
 * 事件（FIFO front 保留，应用层按 TX_FAILED 重试失败包）。这与标准"ACK 重试耗尽"
 * 失败路径的最终状态一致（INT_TX_FAILED + IDLE + FIFO 不变），不 flush、不 reinit。 */
static int esb_recover_tx_wedge(void)
{
	/* 1) 屏蔽 radio ISR：清理/强制 DISABLE 期间不允许 DISABLED/END 被并发消费。 */
	irq_disable(ESB_RADIO_IRQ_NUMBER);
	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

	/* 2) 清所有可能残留的 PPI/DPPI：wait-for-ACK（CC0→DISABLE）、硬件重传
	 *    （CC1→TXEN）、tx/rx 启动链（EGU→TXEN/RXEN + 定时器启动）。不清会让残留
	 *    通道在恢复后的正常发射期间误触发 DISABLE/TXEN（本方案最大风险点）。 */
	esb_ppi_for_wait_for_ack_clear();
	esb_ppi_for_retransmission_clear();
	esb_ppi_for_txrx_clear(false, true);

	/* 3) 停/清 ESB 系统定时器与 compare 事件（CC0/CC1/CC3） */
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE0);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE3);

	/* 4) 去掉残留 short，清 DISABLED/END 事件（本次恢复以轮询 DISABLED 为准） */
	nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_event_clear(NRF_RADIO, ESB_RADIO_EVENT_END);

	/* 5) 强制 DISABLE，有界轮询（≤200µs） */
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

	bool disabled = false;

	for (size_t i = 0; i < 200; i++) {
		if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
			disabled = true;
			break;
		}
		k_busy_wait(1);
	}
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	if (!disabled) {
		/* 失败交给调用方 reinit 兜底；恢复 DISABLED 中断使能，保持 SDK 正常约定。 */
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
		irq_enable(ESB_RADIO_IRQ_NUMBER);
		return -ETIMEDOUT;
	}

	/* 6) 清 FEM/PA、停定时器，确定性回 IDLE 并发 TX_FAILED（FIFO front 保留）。
	 *    irq_lock 保护 interrupt_flags（事件 ISR 会 get_and_clear_irqs()）。 */
	esb_fem_pa_reset();
	mpsl_fem_lna_configuration_clear();
	mpsl_fem_disable();
	errata216_off();
	on_radio_disabled = NULL;
	retransmits_remaining = 0;
	last_tx_attempts = esb_cfg.retransmit_count + 1;
	esb_state = ESB_STATE_IDLE;

	const unsigned int flags_key = irq_lock();

	interrupt_flags |= INT_TX_FAILED_MSK;
	set_evt_interrupt();
	irq_unlock(flags_key);

	/* radio 已 Disabled；恢复 DISABLED 中断/NVIC 使能，回到 SDK 正常空转约定
	 *（下一次 start_tx_transaction 也会重新使能，属双保险）。 */
	nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
	irq_enable(ESB_RADIO_IRQ_NUMBER);
	return 0;
}

int esb_recover_wedged_radio(void)
{
	/* pixel_slime：轻量恢复（issue #3 / #4）。
	 * - PTX_RX_ACK（原有路径，逐字节不变）：等待 ACK 的 PPI 失效时 radio 永久停在 RX；
	 *   清等待 PPI/定时器 → 强制 DISABLE → 让 DISABLED 中断走正常的
	 *   on_radio_disabled_tx_wait_for_ack 失败分支（retransmit_count=0 → TX_FAILED → IDLE）。
	 * - PTX_TX / PTX_TX_ACK / PTX_TXIDLE（issue #4 新增）：发射中途卡死，走
	 *   esb_recover_tx_wedge() 的确定性清理（见该函数注释）。
	 * - PRX / PRX_SEND_ACK（dongle 为接收端）：一律不碰 radio/PPI，返回 -EINVAL。
	 * 全程不 flush FIFO、不 reinit、不重注册；失败包由应用层按 TX_FAILED 重试。 */
	if (!esb_initialized || (esb_state == ESB_STATE_IDLE)) {
		return -EINVAL;
	}

	if (esb_state != ESB_STATE_PTX_RX_ACK) {
		if ((esb_state == ESB_STATE_PTX_TX) || (esb_state == ESB_STATE_PTX_TX_ACK) ||
		    (esb_state == ESB_STATE_PTX_TXIDLE)) {
			return esb_recover_tx_wedge();
		}

		/* PRX / PRX_SEND_ACK 或未知状态：接收端安全，不做任何 radio 操作。 */
		return -EINVAL;
	}

	/* 1) 清 wait-for-ACK 与硬件重传 PPI。必须清：残留的 CC0 比较会在后续 TX 期间
	 *    通过 PPI 误触发 RADIO.DISABLE，打断正常发射——这是本方案的最大风险点。 */
	esb_ppi_for_wait_for_ack_clear();
	esb_ppi_for_retransmission_clear();

	/* 2) 停/清 ESB 系统定时器并清 compare 事件，避免遗留事件推进/打断状态机。 */
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
	nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE0);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE1);
	nrf_timer_event_clear(esb_timer.p_reg, NRF_TIMER_EVENT_COMPARE3);

	/* 3) 去掉可能残留在 DISABLED 事件上的短接，确保强制 DISABLE 后 radio 停在
	 *    Disabled（正常等 ACK 期间的 shorts 与 radio_shorts_common 一致，此步为防御）。 */
	nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);

	/* 4) 强制 DISABLE：DISABLED 中断会在 ISR 中调用 on_radio_disabled_tx_wait_for_ack，
	 *    由其清 FEM LNA/禁用 FEM、按重传计数走 TX_FAILED 分支并把 esb_state 置 IDLE。 */
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

	/* 5) 有界等待（≤200µs）。必须在中断可抢占的线程上下文调用（不可在 ISR 或持
	 *    irq_lock 时调用），DISABLED ISR 才能执行并推进状态机。 */
	for (size_t i = 0; i < 200; i++) {
		if ((esb_state == ESB_STATE_IDLE) &&
		    (nrf_radio_state_get(NRF_RADIO) == NRF_RADIO_STATE_DISABLED)) {
			return 0;
		}
		k_busy_wait(1);
	}

	/* 超时：若状态机已回 IDLE（radio 可能已被新的 TX 立即占用），仍视为恢复成功；
	 * 否则交回调用方升级到 reinit 兜底。 */
	if (esb_state == ESB_STATE_IDLE) {
		return 0;
	}

	return -ETIMEDOUT;
}

int esb_start_rx(void)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	on_radio_disabled = on_radio_disabled_rx;

	if (fast_switching) {
		nrf_radio_shorts_set(NRF_RADIO, radio_shorts_common);
		nrf_radio_int_enable(NRF_RADIO, ESB_RADIO_INT_END_MASK);
	} else {
		nrf_radio_shorts_set(NRF_RADIO, prx_rx_shorts());
	}

	nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);

	esb_state = ESB_STATE_PRX;

	nrf_radio_rxaddresses_set(NRF_RADIO, esb_addr.rx_pipes_enabled);
	nrf_radio_frequency_set(NRF_RADIO, (RADIO_BASE_FREQUENCY + esb_addr.rf_channel));
	atomic_clear_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG);
	nrf_radio_packetptr_set(NRF_RADIO, rx_payload_buffer);

	NVIC_ClearPendingIRQ(ESB_RADIO_IRQ_NUMBER);
	irq_enable(ESB_RADIO_IRQ_NUMBER);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_PAYLOAD);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	esb_ppi_for_txrx_set(true, false);
	esb_fem_for_rx_set();

	radio_start();

	return 0;
}

int esb_stop_rx(void)
{
	if ((esb_state != ESB_STATE_PRX) && (esb_state != ESB_STATE_PRX_SEND_ACK)) {
		return -EINVAL;
	}

	on_radio_disabled = NULL;

	esb_ppi_for_txrx_clear(true, false);
	esb_fem_reset();

	nrf_radio_shorts_disable(NRF_RADIO, 0xFFFFFFFF);
	nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

	while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		/* wait for register to settle */
	}

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

	esb_state = ESB_STATE_IDLE;
	errata216_off();

	return 0;
}

int esb_flush_tx(void)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	unsigned int key = irq_lock();

	tx_fifo.count = 0;
	tx_fifo.back = 0;
	tx_fifo.front = 0;

	for (size_t i = 0; i < CONFIG_ESB_TX_FIFO_SIZE; i++) {
		ack_pl_wrap[i].in_use = false;
		ack_pl_wrap[i].p_next = NULL;
	}

	for (size_t i = 0; i < CONFIG_ESB_PIPE_COUNT; i++) {
		ack_pl_wrap_pipe[i] = NULL;
	}

	irq_unlock(key);

	return 0;
}

int esb_pop_tx(void)
{
	if (!esb_initialized) {
		return -EACCES;
	}
	if (tx_fifo.count == 0) {
		return -ENODATA;
	}

	unsigned int key = irq_lock();

	if (++tx_fifo.back >= CONFIG_ESB_TX_FIFO_SIZE) {
		tx_fifo.back = 0;
	}
	tx_fifo.count--;

	irq_unlock(key);

	return 0;
}

bool esb_tx_full(void)
{
	return tx_fifo.count >= CONFIG_ESB_TX_FIFO_SIZE;
}

int esb_flush_rx(void)
{
	if (!esb_initialized) {
		return -EACCES;
	}

	unsigned int key = irq_lock();

	rx_fifo.count = 0;
	rx_fifo.back = 0;
	rx_fifo.front = 0;

	memset(rx_pipe_info, 0, sizeof(rx_pipe_info));

	irq_unlock(key);

	return 0;
}

int esb_set_address_length(uint8_t length)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (!((length > 2) && (length < 6))) {
		return -EINVAL;
	}

	esb_addr.addr_length = length;

	update_rf_payload_format(esb_cfg.payload_length);

	return 0;
}

int esb_set_base_address_0(const uint8_t *addr)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (addr == NULL) {
		return -EINVAL;
	}

	memcpy(esb_addr.base_addr_p0, addr, sizeof(esb_addr.base_addr_p0));

	update_radio_addresses(ADDR_UPDATE_MASK_BASE0);

	return 0;
}

int esb_set_base_address_1(const uint8_t *addr)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (addr == NULL) {
		return -EINVAL;
	}

	memcpy(esb_addr.base_addr_p1, addr, sizeof(esb_addr.base_addr_p1));

	update_radio_addresses(ADDR_UPDATE_MASK_BASE1);

	return 0;
}

int esb_set_prefixes(const uint8_t *prefixes, uint8_t num_pipes)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (prefixes == NULL) {
		return -EINVAL;
	}
	if (!(num_pipes <= CONFIG_ESB_PIPE_COUNT)) {
		return -EINVAL;
	}

	memcpy(esb_addr.pipe_prefixes, prefixes, num_pipes);

	esb_addr.num_pipes = num_pipes;
	esb_addr.rx_pipes_enabled = BIT_MASK_UINT_8(num_pipes);

	update_radio_addresses(ADDR_UPDATE_MASK_PREFIX);

	return 0;
}

int esb_update_prefix(uint8_t pipe, uint8_t prefix)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (pipe >= CONFIG_ESB_PIPE_COUNT) {
		return -EINVAL;
	}

	esb_addr.pipe_prefixes[pipe] = prefix;

	update_radio_addresses(ADDR_UPDATE_MASK_PREFIX);

	return 0;
}

int esb_enable_pipes(uint8_t enable_mask)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if ((enable_mask | BIT_MASK_UINT_8(CONFIG_ESB_PIPE_COUNT)) !=
	    BIT_MASK_UINT_8(CONFIG_ESB_PIPE_COUNT)) {
		return -EINVAL;
	}

	esb_addr.rx_pipes_enabled = enable_mask;

	return 0;
}

int esb_set_rf_channel(uint32_t channel)
{
	if (channel > 100) {
		return -EINVAL;
	}

	if (esb_state != ESB_STATE_IDLE) {
		if (IS_ENABLED(CONFIG_ESB_FAST_CHANNEL_SWITCHING)) {
			if (esb_state == ESB_STATE_PRX) {
				fast_switchinng_set_channel(channel);
			} else {
				atomic_set_bit(&esb_addr.rf_channel_flags, RF_CHANNEL_UPDATE_FLAG);
			}
		} else {
			return -EBUSY;
		}
	}

	esb_addr.rf_channel = channel;

	return 0;
}

int esb_get_rf_channel(uint32_t *channel)
{
	if (channel == NULL) {
		return -EINVAL;
	}

	*channel = esb_addr.rf_channel;

	return 0;
}

int esb_get_rx_stats(struct esb_rx_stats *out)
{
	if (out == NULL) {
		return -EINVAL;
	}

	/* irq_lock 内快照，保证三项计数来自同一时刻（计数器在射频 ISR 内 atomic 自增）。 */
	unsigned int key = irq_lock();

	out->rx_ok = (uint32_t)atomic_get(&rx_stat_ok);
	out->rx_crc_err = (uint32_t)atomic_get(&rx_stat_crc_err);
	out->rx_fifo_drop = (uint32_t)atomic_get(&rx_stat_fifo_drop);
	out->rx_addr_hit = (uint32_t)atomic_get(&rx_stat_addr_hit);
	out->rx_end_events = (uint32_t)atomic_get(&rx_stat_end_events);

	irq_unlock(key);

	return 0;
}

int esb_set_tx_power(int8_t tx_output_power)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	esb_cfg.tx_output_power = tx_output_power;

	return 0;
}

int esb_set_retransmit_delay(uint16_t delay)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (delay < RETRANSMIT_DELAY_MIN) {
		return -EINVAL;
	}

	esb_cfg.retransmit_delay = delay;

	return 0;
}

int esb_set_retransmit_count(uint16_t count)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	esb_cfg.retransmit_count = count;

	return 0;
}

int esb_set_bitrate(enum esb_bitrate bitrate)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}

	esb_cfg.bitrate = bitrate;

	return update_radio_bitrate() ? 0 : -EINVAL;
}

int esb_reuse_pid(uint8_t pipe)
{
	if (esb_state != ESB_STATE_IDLE) {
		return -EBUSY;
	}
	if (!(pipe < CONFIG_ESB_PIPE_COUNT)) {
		return -EINVAL;
	}

	pids[pipe] = (pids[pipe] + PID_MAX) % (PID_MAX + 1);

	return 0;
}
