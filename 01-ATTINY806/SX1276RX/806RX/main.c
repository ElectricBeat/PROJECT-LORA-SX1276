/*
 * 806RX.c
 *
 * Created: 26-07-2025 13:24:54
 * Author : SRIDHAR
 */ 

// rx.c - ATtiny806 + SX1278 LoRa Receiver
#define F_CPU 3333333UL
#include <avr/io.h>
#include <avr/eeprom.h>
#include <util/delay.h>

// Pin definitions
#define CS_PIN						PIN4_bm													// PA4 as output
#define RESET_PIN					PIN5_bm													// PB5 as output

#define RED_LED_PIN					PIN2_bm													// PC3 as output

#define RELAY_1_PIN					PIN4_bm													// PB4 as output
#define RELAY_2_PIN					PIN5_bm													// PA5 as output
#define RELAY_3_PIN					PIN6_bm													// PA6 as output
#define RELAY_4_PIN					PIN7_bm													// PA7 as output

#define SWITCH_1_PIN				PIN1_bm													// PC1 as input
#define SWITCH_2_PIN				PIN1_bm													// PB1 as input

// EEPROM variable
uint8_t addr					    = 0x00;													// Default EEPROM address
uint8_t data						= 0x00;													// Default EEPROM value
uint8_t readBack;
uint16_t count_time;
uint8_t read_ok						= 0;

// --- SPI Initialization (Slave Mode) ---
void SPI_init(void)
{
	PORTA.DIRSET					= PIN1_bm | PIN3_bm | CS_PIN;							// MOSI (PA1), SCK (PA3), CS (PA4) as output
	PORTA.DIRCLR					= PIN2_bm;												// MISO (PA2) as input
	PORTA.OUTSET					= CS_PIN;												// CS high initially

	SPI0.CTRLA						= SPI_ENABLE_bm | SPI_MASTER_bm | SPI_PRESC_DIV16_gc;	// Enable, Master, F_CPU/16
	SPI0.CTRLB						= 0;													// SPI Mode 0
}

// --- SPI Data Transfer ---
uint8_t SPI_transfer(uint8_t data)
{
	SPI0.DATA = data;																		// Load data into SPI data register to start transmission
	while (!(SPI0.INTFLAGS & SPI_IF_bm));													// Wait until transfer is complete (SPI Interrupt Flag is set)
	return SPI0.DATA;																		// Return the data received from the slave
}

// --- SX1278 Register Write ---
// addr: Register address (MSB will be set for write operation)
// val: Value to write to the register
void SX1278_write(uint8_t addr, uint8_t val)
{
	PORTA.OUTCLR					= CS_PIN;												// Pull CS low to select LoRa module
	SPI_transfer(addr | 0x80);																// Send register address with MSB set (write command)
	SPI_transfer(val);																		// Send the value to write
	PORTA.OUTSET					= CS_PIN;												// Pull CS high to deselect LoRa module
}

// --- SX1278 Register Read ---
// addr: Register address (MSB will be cleared for read operation)
// Returns: Value read from the register
uint8_t SX1278_read(uint8_t addr)
{
	PORTA.OUTCLR					= CS_PIN;												// Pull CS low to select LoRa module
	SPI_transfer(addr & 0x7F);																// Send register address with MSB cleared (read command)
	uint8_t val						= SPI_transfer(0x00);									// Send dummy byte to receive data from slave
	PORTA.OUTSET					= CS_PIN;												// Pull CS high to deselect LoRa module
	return val;
}

// --- SX1278 Hardware Reset ---
void SX1278_reset(void)
{
	PORTA.DIRSET					= RESET_PIN;											// Set RESET_PIN as output
	PORTA.OUTCLR					= RESET_PIN;											// Pull RESET_PIN LOW to hold LoRa in reset
	_delay_ms(100);																			// Increased delay for reliability (was 20ms)
	PORTA.OUTSET					= RESET_PIN;											// Pull RESET_PIN HIGH to release LoRa from reset
	_delay_ms(100);																			// Increased delay for reliability (was 20ms)
}

// --- SX1278 Module Initialization ---
void SX1278_init(void)
{
	SX1278_write(0x01, 0x80);																// RegOpMode: Set to LoRa mode and Sleep state
	_delay_ms(10);
	SX1278_write(0x01, 0x81);																// RegOpMode: Set to LoRa mode and Standby state
	SX1278_write(0x0E, 0x00);																// RegFifoTxBaseAddr: Set FIFO TX base address to 0
	SX1278_write(0x0F, 0x00);																// RegFifoRxBaseAddr: Set FIFO RX base address to 0

	// Frequency: 434 MHz
	// FRF = Freq * 2^19 / F_XTAL (where F_XTAL is 32MHz for SX1278)
	// 434,000,000 * 524288 / 32,000,000 = 7119872 (0x6C8000)
	SX1278_write(0x06, 0x6C);																// RegFrfMsb (MSB of frequency)
	SX1278_write(0x07, 0x80);																// RegFrfMid (MID byte of frequency)
	SX1278_write(0x08, 0x00);																// RegFrfLsb (LSB of frequency)

	SX1278_write(0x1D, 0x72);																// RegModemConfig1: BW = 125kHz, CR = 4/5 (MUST match TX)
	SX1278_write(0x1E, 0x74);																// RegModemConfig2: SF7, CRC ON (MUST match TX)
	SX1278_write(0x09, 0xFF);																// RegPaConfig: Max Power (should match TX power settings)
	// For true +20dBm, uncomment this if TX also uses it:
	// SX1278_write(0x5A, 0x87);															// RegPaDac: Enable +20dBm output (PA_BOOST)

	SX1278_write(0x0D, 0x00);																// RegFifoAddrPtr: Set FIFO pointer to 0 for RX
	SX1278_write(0x01, 0x85);																// RegOpMode: Set to RX Continuous mode
}

// --- SX1278 Wait for Valid Packet (MODIFIED FOR 2-BYTE PAYLOAD) ---
void SX1278_waitForValidPacket(void)
{
	// Define the expected payload for validation
	const uint8_t EXPECTED_PAYLOAD_LEN = 2;
	const uint8_t EXPECTED_BYTE1 = readBack;
//	const uint8_t EXPECTED_BYTE2 = 0x51;
//  const uint8_t EXPECTED_BYTE3 = 0x55;

	uint8_t received_payload[EXPECTED_PAYLOAD_LEN];											// Buffer to store received bytes
	uint8_t packet_len = 0;																	// Actual length of the received packet

	// Read interrupt flags
	uint8_t irq_flags = SX1278_read(0x12);													// RegIrqFlags

	// Check for RxDone interrupt (bit 6 of RegIrqFlags)
	if (irq_flags & 0x40)																	// RxDone flag (0x40)
	{		
		// Check for CRC error (bit 5 of RegIrqFlags)
		if (!(irq_flags & 0x20))															// No CRC error (0x20 is RxCrcError flag)
		{
			packet_len = SX1278_read(0x13);													// Get the length of the received packet (RegRxNbBytes)

			// Get the current FIFO address pointer
			// This is the address of the first byte of the received packet
			uint8_t rx_fifo_start_addr = SX1278_read(0x10);									// RegFifoRxCurrentAddr

			// Set the FIFO address pointer to the start of the received packet
			SX1278_write(0x0D, rx_fifo_start_addr);											// RegFifoAddrPtr

			// Read the received bytes from FIFO
			// Ensure we don't read more than our buffer size or expected length
 			if (packet_len > EXPECTED_PAYLOAD_LEN)											 // Cap at expected length if it's longer
 			{
 				packet_len = EXPECTED_PAYLOAD_LEN;
 			}
 			if (packet_len > sizeof(received_payload))										// Also cap at buffer size
 			{
 				packet_len = sizeof(received_payload);
 			}
			for (uint8_t i = 0; i < packet_len; i++)
			{
				received_payload[i] = SX1278_read(0x00);									// Read byte from FIFO (address 0x00)
			}

			// Validate the received payload
			if(!(PORTB.IN & SWITCH_2_PIN))
			{
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X51) // Check all three bytes
				{
				    PORTC.OUTSET					= RED_LED_PIN;

					PORTB.OUTCLR					= RELAY_1_PIN;							// Turn ON
					_delay_ms(500);
					PORTB.OUTSET					= RELAY_1_PIN;							// Turn OFF
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X52) // Check all three bytes
				{
				    PORTC.OUTSET					= RED_LED_PIN;

					PORTA.OUTCLR					= RELAY_2_PIN;							// Turn ON
					_delay_ms(500);
					PORTA.OUTSET					= RELAY_2_PIN;							// Turn OFF
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X53) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTA.OUTCLR					= RELAY_3_PIN;							// Turn ON
					_delay_ms(500);
					PORTB.OUTSET					= RELAY_3_PIN;							// Turn OFF
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X54) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTA.OUTCLR					= RELAY_4_PIN;							// Turn ON
					_delay_ms(500);
					PORTA.OUTSET					= RELAY_4_PIN;							// Turn OFF
					_delay_ms(20);
				}
			}
			else
			{
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X51) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTB.OUTCLR					= RELAY_1_PIN;							// Turn ON
					_delay_ms(500);
					PORTB.OUTSET					= RELAY_1_PIN;							// Turn OFF
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X52) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTA.OUTCLR					= RELAY_2_PIN;							// Turn ON
					_delay_ms(500);
					PORTA.OUTSET					= RELAY_2_PIN;							// Turn OFF
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X53) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTB.OUTCLR					= RELAY_1_PIN;							// Turn ON
					PORTA.OUTCLR					= RELAY_3_PIN;							// Turn ON
					_delay_ms(500);
					PORTB.OUTSET					= RELAY_1_PIN;							// Turn OFF
					PORTA.OUTSET					= RELAY_3_PIN;							// Turn OFF
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X54) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTA.OUTCLR					= RELAY_2_PIN;							// Turn ON
					PORTA.OUTCLR					= RELAY_3_PIN;							// Turn ON
					_delay_ms(500);
					PORTA.OUTSET					= RELAY_2_PIN;							// Turn OFF
					PORTA.OUTSET					= RELAY_3_PIN;							// Turn OFF
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X55) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTB.OUTCLR					= RELAY_1_PIN;							// Turn ON
					PORTA.OUTCLR					= RELAY_4_PIN;							// Turn ON
					_delay_ms(500);
					PORTB.OUTSET					= RELAY_1_PIN;							// Turn OFF
					PORTA.OUTSET					= RELAY_4_PIN;							// Turn OFF			
					_delay_ms(20);
				}
				if (packet_len == EXPECTED_PAYLOAD_LEN && received_payload[0] == EXPECTED_BYTE1 && received_payload[1] == 0X56) // Check all three bytes
				{
					PORTC.OUTSET					= RED_LED_PIN;

					PORTA.OUTCLR					= RELAY_2_PIN;							// Turn ON
					PORTA.OUTCLR					= RELAY_4_PIN;							// Turn ON
					_delay_ms(500);
					PORTA.OUTSET					= RELAY_2_PIN;							// Turn OFF
					PORTA.OUTSET					= RELAY_4_PIN;							// Turn OFF
					_delay_ms(20);
				}
			}
			PORTA.OUTSET							= RELAY_1_PIN;							// Turn OFF
			PORTA.OUTSET							= RELAY_2_PIN;							// Turn OFF
			PORTA.OUTSET							= RELAY_3_PIN;							// Turn OFF
			PORTA.OUTSET							= RELAY_4_PIN;							// Turn OFF
		}

		SX1278_write(0x12, 0xFF);															// Clear all interrupt flags by writing 1 to them (Clear IRQ flags (RxDone, RxCrcError, etc.))
	}
	// After processing, ensure module is back in RX Continuous mode
	// This is important because reading from FIFO or clearing IRQs might
	// momentarily take it out of continuous mode, or you might have
	// missed a packet while processing.
	SX1278_write(0x01, 0x85);																// Resume RX Continuous

	PORTC.OUTCLR								= RED_LED_PIN;
}

void SX1278_waitForAdress(void)
{
	// Define the expected payload for validation
	const uint8_t EXPECTED_PAYLOAD_LEN = 2;
	//const uint8_t EXPECTED_BYTE1 = readBack;
	//const uint8_t EXPECTED_BYTE2 = 0x51;
	//const uint8_t EXPECTED_BYTE3 = 0x55;

	uint8_t received_payload[EXPECTED_PAYLOAD_LEN];											// Buffer to store received bytes
	uint8_t packet_len = 0;																	// Actual length of the received packet

	// Read interrupt flags
	uint8_t irq_flags = SX1278_read(0x12);													// RegIrqFlags

	// Check for RxDone interrupt (bit 6 of RegIrqFlags)
	if (irq_flags & 0x40)																	// RxDone flag (0x40)
	{
		// Check for CRC error (bit 5 of RegIrqFlags)
		if (!(irq_flags & 0x20))															// No CRC error (0x20 is RxCrcError flag)
		{
			packet_len = SX1278_read(0x13);													// Get the length of the received packet (RegRxNbBytes)

			// Get the current FIFO address pointer
			// This is the address of the first byte of the received packet
			uint8_t rx_fifo_start_addr = SX1278_read(0x10);									// RegFifoRxCurrentAddr

			// Set the FIFO address pointer to the start of the received packet
			SX1278_write(0x0D, rx_fifo_start_addr);											// RegFifoAddrPtr

			// Read the received bytes from FIFO
			// Ensure we don't read more than our buffer size or expected length
			if (packet_len > EXPECTED_PAYLOAD_LEN)											 // Cap at expected length if it's longer
			{
				packet_len = EXPECTED_PAYLOAD_LEN;
			}
			if (packet_len > sizeof(received_payload))										// Also cap at buffer size
			{
				packet_len = sizeof(received_payload);
			}

			for (uint8_t i = 0; i < packet_len; i++)
			{
				received_payload[i] = SX1278_read(0x00);									// Read byte from FIFO (address 0x00)
			}

			// Validate the received payload
			if (packet_len == EXPECTED_PAYLOAD_LEN)											// Check Payload length
			{
				readBack = received_payload[0];
				read_ok  = 1;
			}
		}

		SX1278_write(0x12, 0xFF);															// Clear all interrupt flags by writing 1 to them (Clear IRQ flags (RxDone, RxCrcError, etc.))
	}
	// After processing, ensure module is back in RX Continuous mode
	// This is important because reading from FIFO or clearing IRQs might
	// momentarily take it out of continuous mode, or you might have
	// missed a packet while processing.
	SX1278_write(0x01, 0x85);																// Resume RX Continuous
}

int main(void)
{
	PORTB.DIRSET					= RESET_PIN;											// Set LoRa control pins as outputs
	PORTC.DIRSET					= RED_LED_PIN;											// Set LED pins as outputs

	PORTB.DIRSET					= RELAY_1_PIN;											// Set RELAY_PIN pins as outputs
	PORTA.DIRSET					= RELAY_2_PIN | RELAY_3_PIN | RELAY_4_PIN;				// Set RELAY_PIN pins as outputs

	PORTC.PIN1CTRL					= PORT_PULLUPEN_bm;										// Enable internal pull-up for the switch
	PORTC.DIRCLR					= SWITCH_1_PIN;											// Set SWITCH_PIN as input

	PORTB.PIN1CTRL					= PORT_PULLUPEN_bm;										// Enable internal pull-up for the switch
	PORTB.DIRCLR					= SWITCH_2_PIN;											// Set SWITCH_PIN as input

	PORTB.OUTSET					= RESET_PIN;											// RESET high initially
	PORTC.OUTCLR					= RED_LED_PIN;											// LED off initially

	PORTB.OUTSET					= RELAY_1_PIN;											// Turn LED ON
	PORTA.OUTSET					= RELAY_2_PIN;											// Turn LED ON
	PORTA.OUTSET					= RELAY_3_PIN;											// Turn LED ON
	PORTA.OUTSET					= RELAY_4_PIN;											// Turn LED ON

	SPI_init();
	SX1278_reset();
	SX1278_init();

	readBack = eeprom_read_byte(addr);														// Read back the stored value
	if (readBack == 0xFF)
	{
		readBack =0x01;																		// check for and process received packets
	}

	while (1)
	{
		SX1278_waitForValidPacket();														// Continuously check for and process received packets
		_delay_ms(10);																		// Small delay to prevent busy-looping too intensely, though polling is inherent

		if (!(PORTC.IN & SWITCH_1_PIN))
		{
			PORTC.OUTSET= RED_LED_PIN;														// Turn Prog LED ON
			read_ok=0;
			count_time=1000;																// 10 seconds address read time

			while((count_time!=0)&&(read_ok==0))
			{
				SX1278_waitForAdress();
				_delay_ms(10);
				count_time--;
			}
			if (read_ok==1)
			{
				eeprom_write_byte(addr,readBack);											// WRITE EEPROM THE RECD ADDRESS
			}
			PORTC.OUTCLR= RED_LED_PIN;														// Turn Prog LED OFF
		}
	}
}