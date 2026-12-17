/*
 RC28 Zoom / RC28T Zoom experimental driver, based on RC28_TX_v1_6_1.
 The RF parameters are scoped to the single characterized Zoom vehicle.
 SPDX-License-Identifier: GPL-3.0-or-later
*/

#if defined(RC28_NRF24L01_INO)

#include "iface_xn297.h"

static const uint8_t RC28_BIND_CHANNEL = 65;
static const uint8_t RC28_BIND_ADDRESS[] = { 0x4C, 0x52, 0x48 };
static const uint8_t RC28_HOPS[] = { 57, 31, 32, 44 };
static const uint16_t RC28_PERIOD = 4040;
static const uint16_t RC28_BIND_PAIR_GAP = 740;
static const uint16_t RC28_TX_TO_RX = 450;
static const uint16_t RC28_RX_POLL = 1000;
static const uint32_t RC28_BIND_PERIOD = 145440;
static const uint16_t RC28_BIND_TIMEOUT_MS = 10000;
static const uint16_t RC28_COLLECT_US = 20000;
static const uint16_t RC28_NEUTRAL_PACKETS = (1000000UL + RC28_PERIOD - 1) / RC28_PERIOD;
static const uint8_t RC28_THROTTLE_DEADBAND = 8;
static const uint8_t RC28_RAW_RX_SIZE = 32;
static const uint16_t RC28_RADIO_OFF_US = 1000;
static const uint16_t RC28_RADIO_START_US = 5000;
static const uint16_t RC28_BIND_TX_START_US = 2200;

static enum {
	RC28_BIND_SHORT,
	RC28_BIND_SEND_SHORT,
	RC28_BIND_LONG,
	RC28_BIND_RX,
	RC28_BIND_POLL,
	RC28_RESTART_TX,
	RC28_CONTROL,
	RC28_IDLE
} rc28_phase;

static uint8_t rc28_id[3], rc28_address[3], rc28_hop;
static uint32_t rc28_bind_start_ms, rc28_bind_wait_us, rc28_first_response_us;
static bool rc28_have_address, rc28_conflict, rc28_armed;
static uint16_t rc28_neutral_left;

static bool RC28_valid_address(const uint8_t *address)
{
	return (address[0] | address[1] | address[2]) != 0 &&
	       (address[0] & address[1] & address[2]) != 0xFF;
}

#ifdef STM32_BOARD
static const uint8_t RC28_PAIRING_VALID = 0xA5;
static const uint8_t RC28_MODEL_ID_SIZE = 4;
static const uint16_t RC28_ADDRESS_OFFSET = RC28_EEPROM_OFFSET + 1 + RC28_MODEL_ID_SIZE;

static bool RC28_read_pairing(uint8_t *address)
{
	for(uint8_t i = 0; i < RC28_MODEL_ID_SIZE; i++)
		if(eeprom_read_byte(RC28_EEPROM_OFFSET + 1 + i) != uint8_t(MProtocol_id >> (8 * i)))
			return false;
	for(uint8_t i = 0; i < sizeof(rc28_address); i++)
		address[i] = eeprom_read_byte(RC28_ADDRESS_OFFSET + i);
	return RC28_valid_address(address);
}

static void RC28_save_pairing()
{
	uint8_t stored_address[sizeof(rc28_address)];
	const bool already_valid = eeprom_read_byte(RC28_EEPROM_OFFSET) == RC28_PAIRING_VALID;
	if(already_valid && RC28_read_pairing(stored_address) &&
	   memcmp(stored_address, rc28_address, sizeof(rc28_address)) == 0)
		return;

	// Commit the marker last so an interrupted write falls back to discovery.
	if(already_valid)
	{
		eeprom_write_byte(RC28_EEPROM_OFFSET, 0);
		if(eeprom_read_byte(RC28_EEPROM_OFFSET) != 0)
			return;
	}
	for(uint8_t i = 0; i < RC28_MODEL_ID_SIZE; i++)
		eeprom_write_byte(RC28_EEPROM_OFFSET + 1 + i, uint8_t(MProtocol_id >> (8 * i)));
	for(uint8_t i = 0; i < sizeof(rc28_address); i++)
		eeprom_write_byte(RC28_ADDRESS_OFFSET + i, rc28_address[i]);

	if(RC28_read_pairing(stored_address) &&
	   memcmp(stored_address, rc28_address, sizeof(rc28_address)) == 0)
		eeprom_write_byte(RC28_EEPROM_OFFSET, RC28_PAIRING_VALID);
}
#endif

static void RC28_send_discovery(uint8_t length)
{
	uint8_t request[11] = { 0x55 };
	memcpy(request + 1, rc28_id, sizeof(rc28_id));
	request[10] = 0xFF;
	XN297_WritePayload(request, length);
}

static void RC28_start_discovery_rx()
{
	// Match the v1.6.1 preamble capture so one FIFO read can contain
	// a reply with any of the observed CRC boundaries.
	uint8_t sync[] = { 0x55, 0x0F, 0x71 };
	XN297_SetTxRxMode(TXRX_OFF);
	NRF24L01_WriteRegisterMulti(NRF24L01_0A_RX_ADDR_P0, sync, sizeof(sync));
	NRF24L01_WriteReg(NRF24L01_11_RX_PW_P0, RC28_RAW_RX_SIZE);
	XN297_SetTxRxMode(RX_EN);
}

static void RC28_check_response(uint8_t *frame)
{
	xn297_lfsr = XN297_SCRAMBLE_SEED;
	for(uint8_t i = 0; i < RC28_RAW_RX_SIZE; i++)
		frame[i] ^= XN297_scramble_byte();

	uint8_t length = 0;
	crc = 0xFFFF;
	for(uint8_t i = 0; i < 30; i++)
	{
		crc16_update(frame[i], 8);
		const uint16_t received = (uint16_t(frame[i + 1]) << 8) | frame[i + 2];
		if(i >= 2 && (crc ^ 0xFFFFU) == received)
		{
			if(length)
				return; // Multiple CRC boundaries are ambiguous.
			length = i + 1;
		}
	}

	// This length includes the address and excludes the CRC.
	if(length < 10 || length > 14 ||
	   frame[0] != RC28_BIND_ADDRESS[2] || frame[1] != RC28_BIND_ADDRESS[1] ||
	   frame[2] != RC28_BIND_ADDRESS[0] || frame[3] != 0x99)
		return;

	uint8_t candidate[3];
	for(uint8_t i = 0; i < 3; i++)
	{
		if(bit_reverse(frame[4 + i]) != rc28_id[i])
		{
			rc28_conflict = true;
			return;
		}
		candidate[i] = bit_reverse(frame[7 + i]);
	}
	if(!RC28_valid_address(candidate) ||
	   (rc28_have_address && memcmp(candidate, rc28_address, sizeof(candidate)) != 0))
	{
		rc28_conflict = true;
		return;
	}

	if(!rc28_have_address)
	{
		memcpy(rc28_address, candidate, sizeof(candidate));
		rc28_first_response_us = micros();
		rc28_have_address = true;
	}
}

static void RC28_drain_discovery_rx()
{
	// RX_EMPTY (FIFO_STATUS bit 0) reflects the FIFO even if RX_DR is stale.
	for(uint8_t i = 0; i < 3 && !(NRF24L01_ReadReg(NRF24L01_17_FIFO_STATUS) & _BV(0)); i++)
	{
		uint8_t frame[RC28_RAW_RX_SIZE];
		NRF24L01_ReadPayload(frame, sizeof(frame));
		RC28_check_response(frame);
	}
}

static uint16_t RC28_send_control()
{
	uint8_t throttle = 0x72, steering = 0x82, trim = 0x7C;
	if(rc28_neutral_left)
		rc28_neutral_left--;
	else
	{
		const uint8_t requested = convert_channel_8b_limit_deadband(THROTTLE,
			0x1C, 0x72, 0xCC, RC28_THROTTLE_DEADBAND);
		if(requested == 0x72)
			rc28_armed = true;
		if(rc28_armed)
		{
			throttle = requested;
			steering = convert_channel_8b_limit_deadband(AILERON, 0xC5, 0x82, 0x3D, 0);
			const int16_t offset = option < 128 ? option : int16_t(option) - 256;
			trim = offset < -124 ? 0 : 124 + offset;
		}
	}

	uint8_t payload[11] = { 0x33, rc28_id[0], rc28_id[1], rc28_id[2],
		0x51, 0x51, 0x51, throttle, steering, trim, 0x06 };
	XN297_RFChannel(RC28_HOPS[rc28_hop]);
	rc28_hop = (rc28_hop + 1) % sizeof(RC28_HOPS);
	XN297_SetPower();
	XN297_WritePayload(payload, sizeof(payload));
	return RC28_PERIOD;
}

static void RC28_enter_control()
{
	BIND_DONE;
	rc28_phase = RC28_CONTROL;
	SEND_MULTI_STATUS_on;
}

static uint16_t RC28_callback()
{
	if (rc28_phase == RC28_RESTART_TX)
	{
		// Keep the XN297 configuration, load the operational address
		// and allow TX to settle before the first control packet.
		XN297_SetTXAddr(rc28_address, sizeof(rc28_address));
		XN297_SetTxRxMode(TX_EN);
		RC28_enter_control();
		return RC28_RADIO_START_US;
	}
	if(rc28_phase == RC28_CONTROL)
		return RC28_send_control();
	if(rc28_phase == RC28_IDLE)
		return RC28_RX_POLL;

	if(rc28_phase == RC28_BIND_POLL)
		RC28_drain_discovery_rx();

	if(IS_BIND_DONE || uint32_t(millis() - rc28_bind_start_ms) >= RC28_BIND_TIMEOUT_MS)
	{
		BIND_DONE;
		XN297_SetTxRxMode(TXRX_OFF);
		SEND_MULTI_STATUS_on;
		rc28_phase = RC28_IDLE;
		debugln("RC28 discovery ended without an address");
		return RC28_RX_POLL;
	}

	if(rc28_phase == RC28_BIND_POLL)
	{
		if(rc28_have_address)
		{
			if(uint32_t(micros() - rc28_first_response_us) < RC28_COLLECT_US)
				return RC28_RX_POLL;
			if(rc28_conflict)
			{
				BIND_DONE;
				XN297_SetTxRxMode(TXRX_OFF);
				SEND_MULTI_STATUS_on;
				rc28_phase = RC28_IDLE;
				debugln("RC28 conflicting discovery responses");
				return RC28_RX_POLL;
			}

			XN297_SetTxRxMode(TXRX_OFF);
			#ifdef STM32_BOARD
				RC28_save_pairing();
				// Flash page transfers can outlast the scheduled callback.
				OCR1A = TCNT1;
			#endif
			rc28_phase = RC28_RESTART_TX;
			return RC28_RADIO_OFF_US;
		}
		if(rc28_bind_wait_us)
		{
			const uint16_t delay_us = rc28_bind_wait_us < RC28_RX_POLL ?
				rc28_bind_wait_us : RC28_RX_POLL;
			rc28_bind_wait_us -= delay_us;
			return delay_us;
		}
		rc28_phase = RC28_BIND_SHORT;
	}

	if(rc28_phase == RC28_BIND_SHORT)
	{
		XN297_SetTxRxMode(TXRX_OFF);
		XN297_RFChannel(RC28_BIND_CHANNEL);
		XN297_SetTxRxMode(TX_EN);
		XN297_SetPower();
		rc28_phase = RC28_BIND_SEND_SHORT;
		return RC28_BIND_TX_START_US;
	}
	if (rc28_phase == RC28_BIND_SEND_SHORT)
	{
		RC28_send_discovery(8);
		rc28_phase = RC28_BIND_LONG;
		return RC28_BIND_PAIR_GAP;
	}
	if(rc28_phase == RC28_BIND_LONG)
	{
		RC28_send_discovery(11);
		rc28_phase = RC28_BIND_RX;
		return RC28_TX_TO_RX;
	}

	RC28_start_discovery_rx();
	rc28_phase = RC28_BIND_POLL;
	// Include the next TX warmup in the on-air interval between pairs.
	rc28_bind_wait_us = RC28_BIND_PERIOD - RC28_BIND_PAIR_GAP - RC28_TX_TO_RX -
	                    RC28_RX_POLL - RC28_BIND_TX_START_US;
	return RC28_RX_POLL;
}

static void RC28_init()
{
	// MPM populates this from its persistent module ID plus receiver number.
	// Use the low three bytes so adjacent receiver numbers produce distinct IDs.
	memcpy(rc28_id, rx_tx_addr + 1, sizeof(rc28_id));
	rc28_bind_start_ms = millis();
	rc28_have_address = false;
	rc28_conflict = false;
	rc28_armed = false;
	rc28_hop = 0;
	rc28_neutral_left = RC28_NEUTRAL_PACKETS;
	rc28_phase = RC28_BIND_SHORT;

	XN297_Configure(XN297_CRCEN, XN297_SCRAMBLED, XN297_1M);
	#ifdef STM32_BOARD
		// MPM leaves bind pending on an explicit request. Always discover
		// in that case, even when there is a saved address for this model.
		if(IS_BIND_DONE && eeprom_read_byte(RC28_EEPROM_OFFSET) == RC28_PAIRING_VALID &&
		   RC28_read_pairing(rc28_address))
		{
			XN297_SetTxRxMode(TXRX_OFF);
			rc28_phase = RC28_RESTART_TX;
			return;
		}
	#endif
	BIND_IN_PROGRESS;
	XN297_SetTXAddr(RC28_BIND_ADDRESS, sizeof(RC28_BIND_ADDRESS));
}

#endif
