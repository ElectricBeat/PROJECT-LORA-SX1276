/*
 * 806TX.c
 *
 * Created: 26-07-2025 13:24:02
 * Author : SRIDHAR
 */ 

// tx.c - ATtiny806 + SX1278 LoRa Transmitter
#define F_CPU 3333333UL
#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>

// Pin definitions
#define CS_PIN						PIN4_bm													// PA4
#define RESET_PIN					PIN5_bm													// PB5

#define POWER_UP_PIN				PIN7_bm													// PA7

#define GREEN_LED_PIN				PIN1_bm													// PB1
#define RED_LED_PIN					PIN0_bm													// PB0

#define SWITCH_1_PIN				PIN5_bm													// PA5
#define SWITCH_2_PIN				PIN6_bm													// PA6
#define SWITCH_3_PIN				PIN0_bm													// PC0
#define SWITCH_4_PIN				PIN1_bm													// PC1
#define SWITCH_5_PIN				PIN2_bm													// PC2
#define SWITCH_6_PIN				PIN3_bm													// PC3

#define REMOTE_ADDRESS				0X0C													// It will be change

uint16_t adc_result = 0;

// --- SPI Initialization (Master Mode) ---
void SPI_init(void)
{
	PORTA.DIRSET					= PIN1_bm | PIN3_bm | CS_PIN;							// MOSI (PA1), SCK (PA3), CS (PA4) as output
	PORTA.DIRCLR					= PIN2_bm;												// MISO (PA2) as input
	PORTA.OUTSET					= CS_PIN;												// CS high initially (LoRa module deselected)

	SPI0.CTRLA						= SPI_ENABLE_bm | SPI_MASTER_bm | SPI_PRESC_DIV16_gc;	// Enable SPI, set as Master, clock speed F_CPU/16 (4MHz/16 = 250kHz)
	SPI0.CTRLB						= 0;													// SPI Mode 0 (CPOL=0, CPHA=0)
}

// --- SPI Data Transfer (Send and Receive a byte) ---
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
	_delay_ms(50);																			// Increased delay for reliability (was 20ms)
	PORTA.OUTSET					= RESET_PIN;											// Pull RESET_PIN HIGH to release LoRa from reset
	_delay_ms(5);																			// Increased delay for reliability (was 20ms)
}

// --- SX1278 Module Initialization ---
void SX1278_init(void)
{
	SX1278_write(0x01, 0x80);																// RegOpMode: Set to LoRa mode and Sleep state
	_delay_ms(10);
	SX1278_write(0x01, 0x81);																// RegOpMode: Set to LoRa mode and Standby state
	SX1278_write(0x0E, 0x00);																// RegFifoTxBaseAddr: Set FIFO TX base address to 0
	SX1278_write(0x0F, 0x00);																// RegFifoRxBaseAddr: Set FIFO RX base address to 0

	// Set frequency to 434 MHz
	// FRF = Freq * 2^19 / F_XTAL (where F_XTAL is 32MHz for SX1278)
	// 434,000,000 * 524288 / 32,000,000 = 7119872 (0x6C8000)
	SX1278_write(0x06, 0x6C);																// RegFrfMsb (MSB of frequency)
	SX1278_write(0x07, 0x80);																// RegFrfMid (MID byte of frequency)
	SX1278_write(0x08, 0x00);																// RegFrfLsb (LSB of frequency)

	SX1278_write(0x1D, 0x72);																// RegModemConfig1: Bandwidth = 125kHz (0111), Coding Rate = 4/5 (001) -> 01110010b
	SX1278_write(0x1E, 0x74);																// RegModemConfig2: Spreading Factor 7 (0111), CRC ON (1) -> 01110100b
	SX1278_write(0x09, 0xFF);																// RegPaConfig: Max Power (+17dBm without boost)
	// Uncomment the line below for true +20dBm output on SX1278 (requires RegPaDac)
	//SX1278_write(0x5A, 0x87);																// RegPaDac: Enable +20dBm output (PA_BOOST)
}

// --- SX1278 Transmit Function (MODIFIED FOR 3-BYTE PAYLOAD) ---
// Now accepts three bytes for the payload
void SX1278_transmit(uint8_t byte1, uint8_t byte2)
{
	SX1278_write(0x01, 0x81);																// RegOpMode: Standby mode
	SX1278_write(0x0D, 0x00);																// RegFifoAddrPtr: Set FIFO address pointer to 0

	// Write payload to FIFO
	PORTA.OUTCLR					= CS_PIN;												// Select LoRa module
	SPI_transfer(0x80);																		// FIFO write command (address 0x00 with MSB set)
	SPI_transfer(byte1);																	// Write the first byte of payload
	SPI_transfer(byte2);																	// Write the second byte of payload
	//	SPI_transfer(byte3);																// **NEW: Write the third byte of payload**
	PORTA.OUTSET					= CS_PIN;												// Deselect LoRa module

	SX1278_write(0x22, 2);																	// RegPayloadLength: Set payload length to 2 bytes (changed from 2)

	SX1278_write(0x01, 0x83);																// RegOpMode: Set to TX mode

	while (!(SX1278_read(0x12) & 0x08))														// Wait for TxDone (polling RegIrqFlags for bit 2)
	{
		_delay_ms(1);
	}
	SX1278_write(0x12, 0xFF);																// RegIrqFlags: Clear all IRQ flags
	SX1278_write(0x01, 0x81);																// RegOpMode: Back to Standby mode
}

void ADC0_init(void)
{
	PORTB.DIRCLR					= PIN4_bm;												// Set PB4 as input
	VREF.CTRLA						= VREF_ADC0REFSEL_2V5_gc;								// Enable and select internal 2.5V reference // Internal 2.5V reference
	VREF.CTRLB						= VREF_ADC0REFEN_bm;									// Enable reference for ADC0
	ADC0.CTRLC						= ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV4_gc;				// Configure ADC clock and reference // Use internal VREF (2.5V) // 4MHz / 4 = 1MHz ADC clock
	ADC0.CTRLA						= ADC_ENABLE_bm | ADC_RESSEL_10BIT_gc;					// Enable ADC and set resolution to 10-bit
	ADC0.MUXPOS						= ADC_MUXPOS_AIN9_gc;									// Select ADC channel (AIN9 = PB4)
}

uint16_t ADC0_read(void)
{
    ADC0.COMMAND					= ADC_STCONV_bm;										// Start conversion
    while (!(ADC0.INTFLAGS & ADC_RESRDY_bm));												// Wait for result
    ADC0.INTFLAGS					= ADC_RESRDY_bm;										// Clear flag
    return ADC0.RES;																			// Return result
}

void LED_Blink()
{
	adc_result = ADC0_read();																// You can now use adc_result (0–1023 for 10-bit default)
	if (adc_result < 512)
	{
		PORTB.OUTSET				= RED_LED_PIN;
		_delay_ms(300);
		PORTB.OUTCLR				= RED_LED_PIN;
		_delay_ms(300);
	}
	else
	{
		PORTB.OUTSET				= GREEN_LED_PIN;
		_delay_ms(300);
		PORTB.OUTCLR				= GREEN_LED_PIN;
		_delay_ms(300);
	}
//	PORTA.OUTCLR					= POWER_UP_PIN;											// POWER UP PIN high initially
//	_delay_ms(3000);
}

int main(void)
{
	PORTA.DIRSET					= POWER_UP_PIN;											// Set POWER_UP_PIN as outputs
	PORTA.DIRSET					= CS_PIN;												// Set LoRa control pins as outputs

	PORTB.DIRSET					= RESET_PIN | RED_LED_PIN | GREEN_LED_PIN;				// Set LoRa LED as outputs

	PORTA.DIRCLR					= SWITCH_1_PIN | SWITCH_2_PIN;							// Set SWITCH_PIN as input
	PORTC.DIRCLR					= SWITCH_3_PIN | SWITCH_4_PIN | SWITCH_5_PIN | SWITCH_6_PIN;	// Set SWITCH_PIN as input

	PORTB.OUTCLR					= RED_LED_PIN;											// Ensure LED is off initially
	PORTB.OUTCLR					= GREEN_LED_PIN;										// Ensure LED is off initially

	PORTA.OUTSET					= CS_PIN;												// CS high initially
	PORTB.OUTSET					= RESET_PIN;											// RESET high initially
	PORTA.OUTCLR					= POWER_UP_PIN;											// POWER UP PIN low initially

	SPI_init();
	SX1278_reset();
	SX1278_init();

	ADC0_init();

	while (1)
	{
		if (!(PORTA.IN & SWITCH_1_PIN))														// Check if switch is pressed (LOW due to pull-up)
		{
			_delay_ms(5);																	// Debounce delay
			if (!(PORTA.IN & SWITCH_1_PIN))													// Re-check after debounce
			{
				SX1278_transmit(REMOTE_ADDRESS, 0x51);										// Send payload: 0x00, 0x01, 0x51
				LED_Blink();
				_delay_ms(100);																// Delay after transmission
			}
		}
		if (!(PORTA.IN & SWITCH_2_PIN))														// Check if switch is pressed (LOW due to pull-up)
		{
			_delay_ms(5);																	// Debounce delay
			if (!(PORTA.IN & SWITCH_2_PIN))													// Re-check after debounce
			{
				SX1278_transmit(REMOTE_ADDRESS, 0x52);										// Send payload: 0x00, 0x01, 0x52
				LED_Blink();
				_delay_ms(100);																// Delay after transmission
			}
		}
		if (!(PORTC.IN & SWITCH_3_PIN))														// Check if switch is pressed (LOW due to pull-up)
		{
			_delay_ms(5);																	// Debounce delay
			if (!(PORTC.IN & SWITCH_3_PIN))													// Re-check after debounce
			{
				SX1278_transmit(REMOTE_ADDRESS, 0x53);										// Send payload: 0x00, 0x01, 0x53
				LED_Blink();
				_delay_ms(100);																// Delay after transmission
			}
		}
		if (!(PORTC.IN & SWITCH_4_PIN))														// Check if switch is pressed (LOW due to pull-up)
		{
			_delay_ms(5);																	// Debounce delay
			if (!(PORTC.IN & SWITCH_4_PIN))													// Re-check after debounce
			{
				SX1278_transmit(REMOTE_ADDRESS, 0x54);										// Send payload: 0x00, 0x01, 0x54
				LED_Blink();
				_delay_ms(100);																// Delay after transmission
			}
		}
		if (!(PORTC.IN & SWITCH_5_PIN))														// Check if switch is pressed (LOW due to pull-up)
		{
			_delay_ms(5);																	// Debounce delay
			if (!(PORTC.IN & SWITCH_5_PIN))													// Re-check after debounce
			{
				SX1278_transmit(REMOTE_ADDRESS, 0x55);										// Send payload: 0x00, 0x01, 0x55
				LED_Blink();
				_delay_ms(100);																// Delay after transmission
			}
		}
		if (!(PORTC.IN & SWITCH_6_PIN))														// Check if switch is pressed (LOW due to pull-up)
		{
			_delay_ms(5);																	// Debounce delay
			if (!(PORTC.IN & SWITCH_6_PIN))													// Re-check after debounce
			{
				SX1278_transmit(REMOTE_ADDRESS, 0x56);										// Send payload: 0x00, 0x01, 0x56
				LED_Blink();
				_delay_ms(100);																// Delay after transmission
			}
 		}
 	}
}