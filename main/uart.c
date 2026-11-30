/**
 * @file uart.c
 * @authors Max Miller, Miles Davis
 * @date 10/07/2026
 */

#include "uart.h"
#include "driverlib/interrupt.h"
#include <stdint.h>
#include <stdbool.h>

#define BAUD_RATE 115200
#define CLOCK_RATE 16000000
#define DATA_BITS 0x3 		// 8-bit UART Word Length (page 916)
#define STOP_BITS 1
#define PARITY 0

volatile char uart_data;
volatile char uart_flag;

static volatile unsigned char raw_cmd[13]; 				// Array to build a full command byte-by-byte (Largest defined command is 13 bytes)
static volatile unsigned short raw_cmd_index = 0;		// Current index building command
static volatile unsigned short expected_bytes = 0;		// Stores how many bytes we're expecting based on the request type (0 if we're not reading a command)

static void uart_interrupt_handler();


/**
 * @brief Initilises UART functionality
 */
void uart_init(void){
	// Reset state vars
	raw_cmd_index = 0;
	expected_bytes = 0;
	
	//Turn on PORTB system clock
	// See: https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=340
	SYSCTL_RCGCGPIO_R |= 0b000010;
	timer_waitMillis(1);

	// We want to use UART1 TX & RX 
	// Table 10-2: https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=650
	// Table 10-3: https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=657

	// Register Information
	// AFSEL:  		https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=671
	// RCGCUART:	https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=344
	// PCTL:   		https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=688
	// DEN:    		https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=682
	// DIR:    		https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=663
	
	GPIO_PORTB_AFSEL_R |= 0b00000011;	// enable clock GPIOB
	SYSCTL_RCGCUART_R |= 0b10;      	// enable clock UART1

	// GPIO_PORTB_PCTL_R &= ~0b00010001;	// sets PB0 and PB1
	GPIO_PORTB_PCTL_R |= 0x11;	// pmc0 and pmc1

	GPIO_PORTB_DEN_R |= 0b00000011;		

	GPIO_PORTB_DIR_R &= ~(0b00000001);		// sets pb0 as input	(RX)
	GPIO_PORTB_DIR_R |= 0b0000010;			// sets pb1 as output	(TX)
	
	double fbrd;						// Float baud rate
    int    ibrd;						// Int baud rate

	// UART BAUD RATE: 	https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=903
	fbrd = (double)CLOCK_RATE / (16.0 * BAUD_RATE);
    ibrd = (int)(fbrd);
    fbrd = (fbrd - ibrd) * 64 + 0.5;

	int line_ctrl = (DATA_BITS << 5) + (PARITY << 1);

	UART1_CTL_R &= ~0b1;      			// disable UART1 (page 918)
    UART1_IBRD_R = ibrd;        		// write integer portion of BRD to IBRD
    UART1_FBRD_R = (int)fbrd;   		// write fractional portion of BRD to FBRD
    UART1_LCRH_R = line_ctrl;        	// write serial communication parameters (page 916) * 8bit and no parity
    UART1_CC_R   = 0x0;          		// use system clock as clock source (page 939) 
    UART1_CTL_R |= 0b1;        			// enable UART1

    // Enable interrupts for receiving bytes through UART1
    UART1_IM_R |= 0b10000; //enable interrupt on receive - page 924

    // Find the NVIC enable register and bit responsible for UART1 in table 2-9
    // Note: NVIC register descriptions are found in chapter 3.4
    NVIC_EN0_R |= 0b1000000; //enable uart1 interrupts - page 104

    // Find the vector number of UART1 in table 2-9 ! UART1 is 22 from vector number page 104
    IntRegister(INT_UART1, uart_interrupt_handler); //give the microcontroller the address of our interrupt handler - page 104 22 is the vector number
}


void uart_sendChar(char data) {
	while((UART1_FR_R & 0x20) != 0);

	UART1_DR_R = data;
}


void uart_sendResp(char cmd, char status) {
	uart_sendChar(cmd);
	uart_sendChar(status);
}


/**
 * @brief Get most recent command
 * 
 * @return command_id (0 if command isn't complete)
 */
unsigned char uart_getCMD() {
	if (!uart_flag) { return 0; }

	int i;
	
	for (i = 0; i < expected_bytes; i++) {
        printf("%02X", raw_cmd[i]);
    }
    printf("\n");
}


int uart_char_avl() {
	return uart_flag;
}


void uart_sendStr(const char *data) {
	// While not equal to null
	while(*data != '\0') {
		uart_sendChar(*data);
		data++;
	}
}


/**
 * @brief Takes first frame of command and sets expected_bytes to the appropriate value
 * 
 * @param c first byte of command
 */
static void read_cmd_frame(char* c) {
	switch (*c) {
		case 0x01:
			expected_bytes = 3;
			break;
		case 0x02:
			expected_bytes = 3;
			break;
		case 0x03:
			expected_bytes = 13;
			break;
		case 0x04:
			expected_bytes = 1;
			break;
		case 0x05:
			expected_bytes = 1;
			break;
		case 0x06:
			expected_bytes = 1;
			break;
		case 0x08:
			expected_bytes = 1;
			break;
		case 0x09:
			expected_bytes = 1;
			break;
		default:
			expected_bytes = 0;
			break;
	}
}


/**
 * @brief 	Handle UART frame
 * 			saving it to the appropriate internal state vars
 * 
 * @pre UART1_FR_R & 0x10 != 0
 * 
 * @return char representing the recieved frame
 */
static char receive(void) {
	static char byte;

	// If there's an error, don't attempt to recieve
	if (UART1_DR_R & 0b111100000000) {
		// Reset state
		raw_cmd_index = 0;
		expected_bytes = 0;
		return 0;
	}

	byte = (char)(UART1_DR_R & 0xFF);

	if (raw_cmd_index == 0) {
		read_cmd_frame(&byte);
	}

	raw_cmd[raw_cmd_index] = byte;

	raw_cmd_index++;

	if (raw_cmd_index == expected_bytes) {
		uart_flag = 1;
		raw_cmd_index = 0;
	}

	return byte;
}


/**
 * @brief Handles UART interrupt event
 */
static void uart_interrupt_handler() {
	// Check the Masked Interrup Status
	// If the inturpt isn't for our UART instance, ignore it
	if ((UART1_MIS_R & 0b10000) == 0) {
		return;
	}

	// Handle the data
	receive();
	
	// Clear the interrup   
	UART1_ICR_R &= ~0b10000;

}
