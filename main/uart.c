/**
 * @file uart.c
 * @authors Max Miller, Miles Davis
 * @date 10/07/2026
 */

#include "uart.h"


#define BAUD_RATE 115200
#define CLOCK_RATE 16000000
#define DATA_BITS 0x3 		// 8-bit UART Word Length (page 916)
#define STOP_BITS 1
#define PARITY 0

#define MAX_MSGS 10			// Maximum message count

volatile char uart_flag;

static volatile unsigned char raw_cmd[13]; 				// Array to build a full command byte-by-byte (Largest defined command is 13 bytes)
static volatile unsigned short raw_cmd_index = 0;		// Current index building command
static volatile unsigned short expected_bytes = 0;		// Stores how many bytes we're expecting based on the request type (0 if we're not reading a command)

static UART_Msg_t message;


static int read_cmd_frame(char* c);
static char receive(void);
static void uart_interrupt_handler();

static float bytes_to_float(const volatile unsigned char* arr, int index);
static void float_to_bytes(float f, char* arr, int index);
static signed short bytes_to_short(const volatile unsigned char* arr, int index);
static void int_to_bytes(int i, char* arr, int index);

static void uart_decode();

static void encode_object(ObjectInfo_t obj, char arr[], int index);

/**
 * @brief Initialises UART functionality
 */
void uart_init(void){
	// Reset state vars
	raw_cmd_index = 0;
	expected_bytes = 0;
	
	//Turn on PORT B system clock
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
	// printf("Sending Response: %02X %02X\n", cmd, status);
	uart_sendChar(cmd);
	uart_sendChar(status);
}


void uart_sendPos(Pos_t pos) {	
	char arr[14];

	// Write the command and status bytes
	arr[0] = 0x85;
	arr[1] = 0x00;

	float_to_bytes(pos.x, arr, 2);
	float_to_bytes(pos.y, arr, 6);
	float_to_bytes(pos.a, arr, 10);
	
	/*
	printf("%02X ", arr[0]);
	printf("%02X ", arr[1]);
	printf("%08X ", arr[2]);
	printf("%08X ", arr[6]);
	printf("%08X ", arr[10]);
	printf("\n");
	*/
	
	int i;

	for (i = 0; i < 14; i++) {
		uart_sendChar(arr[i]);
	}

	printf("\n");
}


void uart_sendObjs(ObjectInfo_t objs[], int len) {
	uart_sendChar(0x88);	    // Send Get Object response code
	uart_sendChar(0x00);	    // Send success status

	// Send object length
	uart_sendChar((len >> 8) & 0xFF);
	uart_sendChar(len & 0xFF);
	
	char arr[44];
	int i, j;

	for (i = 0; i < len; i++) {
		encode_object(objs[i], arr, 0);

		for (j = 0; j < 44; j++) {
			uart_sendChar(arr[j]);
		}
	}
} 

void uart_sendAutoScan(ObjectInfo_t objs[], int len) {
	uart_sendChar(0x12);	    // Send Get Object response code

	// Send object length
	uart_sendChar((len >> 8) & 0xFF);
	uart_sendChar(len & 0xFF);
	
	char arr[44];
	int i, j;

	for (i = 0; i < len; i++) {
		encode_object(objs[i], arr, 0);

		for (j = 0; j < 44; j++) {
			uart_sendChar(arr[j]);
		}
	}
} 


/**
 * @brief Get most recent command
 * 
 * @return command_id (0 if command isn't complete)
 */
int uart_update() {
	if (!uart_flag) { return 0; }

	uart_decode();

	uart_flag = 0;

	return 1;
}


/**
 * @brief Get the newest complete message
 * 
 * @return UART_Msg_t of most recent message
 */
UART_Msg_t uart_read() {
	return message;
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
static int read_cmd_frame(char* c) {
	switch (*c) {
		case UART_CMD_MV_REL:
			expected_bytes = 3;
			break;
		case UART_CMD_TN_REL:
			expected_bytes = 3;
			break;
		case UART_CMD_MV_TO:
			expected_bytes = 13;
			break;
		case UART_CMD_HOME:
			expected_bytes = 1;
			break;
		case UART_CMD_POS:
			expected_bytes = 1;
			break;
		case UART_CMD_MAP:
			expected_bytes = 1;
			break;
		case UART_CMD_OBJS:
			expected_bytes = 1;
			break;
		case UART_CMD_DIST:
			expected_bytes = 1;
			break;
		default:
			expected_bytes = 0;
			return 0;
	}
	return 1;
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

	// If we already have a pending command, ignore this one
	if (uart_flag) return 0;

	// If there's an error, don't attempt to recieve
	if (UART1_DR_R & 0b111100000000) {
		// Reset state
		raw_cmd_index = 0;
		expected_bytes = 0;
		return 0;
	}

	byte = (char)(UART1_DR_R & 0xFF);

	// If we should be receiving a command, then read in the frame
	// If it's not a valid command id, then return 0
	if (raw_cmd_index == 0 && !read_cmd_frame(&byte)) {
		printf("Command was invalid %02X\n", byte);
		return 0;
	}

	raw_cmd[raw_cmd_index] = byte;

	raw_cmd_index++;

	if (raw_cmd_index >= expected_bytes) {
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


/**
 * @brief Convert bytes in array from Conductor to a float
 * 
 * @param arr of bytes (chars)
 * @param index of the start of the float
 * @return float 
 */
static float bytes_to_float(const volatile unsigned char* arr, int index) {
	// The frames come in reverse, so we need to flip them back
	uint32_t temp = ((uint32_t)arr[index+3] << 24) |
                    ((uint32_t)arr[index+2] << 16) |
                    ((uint32_t)arr[index+1] << 8)  |
                    ((uint32_t)arr[index]);
	// printf("Building float from %08X\n", temp);

	float result;
	memcpy(&result, &temp, sizeof(result));

	// printf("Got float: %f\n", result);

	return result;
}

/**
 * @brief Convert float to a byte array to send to the conductor
 * 
 * @param float of the start of the float
 * @param arr array to write to
 * @param index start position to write to
 */
static void float_to_bytes(float f, char* arr, int index) {
	char temp[sizeof(float)];

	memcpy(&temp, &f, sizeof(float));

	arr[index+3] = temp[0];
	arr[index+2] = temp[1];
	arr[index+1] = temp[2];
	arr[index+0] = temp[3];

	// printf("from float: %f -> bytes: %2X%2X%2X%2X\n", f, temp[0], temp[1], temp[2], temp[3]);
}


static signed short bytes_to_short(const volatile unsigned char* arr, int index) {

	signed short s = ((signed short)arr[index] << 8) | arr[index + 1];

	// printf("Building short from %02X%02X -> Got: %hX\n", arr[index], arr[index + 1], s);

	return s;
}


/**
 * @brief Convert int to a byte array to send to the conductor
 * 
 * @param i is the int to write
 * @param arr array to write to
 * @param index start position to write to
 */
static void int_to_bytes(int i, char* arr, int index) {
	char temp[sizeof(int)];

	memcpy(&temp, &i, sizeof(int));

	arr[index+3] = temp[0];
	arr[index+2] = temp[1];
	arr[index+1] = temp[2];
	arr[index+0] = temp[3];

	// printf("from int: %d -> bytes: %2X%2X%2X%2X\n", i, temp[0], temp[1], temp[2], temp[3]);
}


/**
 * @brief Decode command and store it in the static message variable
 * @pre uart_flag == 1
 */
static void uart_decode() {
	static UART_Msg_t new_msg;
	new_msg.cmd = raw_cmd[0];

	// printf("Decoding command: %02X\n", raw_cmd[0]);

	switch (raw_cmd[0]) {
		case UART_CMD_MV_REL:
			new_msg.val1 = bytes_to_short(raw_cmd, 1);
			new_msg.val2 = 0;
			new_msg.val3 = 0;
			break;
		case UART_CMD_TN_REL:
			new_msg.val1 = bytes_to_short(raw_cmd, 1);
			new_msg.val2 = 0;
			new_msg.val3 = 0;
			break;
		case UART_CMD_MV_TO:
			new_msg.val1 = bytes_to_float(raw_cmd, 1);
			new_msg.val2 = bytes_to_float(raw_cmd, 5);
			new_msg.val3 = bytes_to_float(raw_cmd, 9);
			break;
		case UART_CMD_HOME:
			expected_bytes = 1;
			new_msg.val1 = 0;
			new_msg.val2 = 0;
			new_msg.val3 = 0;
			break;
		case UART_CMD_POS:
			expected_bytes = 1;
			new_msg.val1 = 0;
			new_msg.val2 = 0;
			new_msg.val3 = 0;
			break;
		case UART_CMD_MAP:
			expected_bytes = 1;
			new_msg.val1 = 0;
			new_msg.val2 = 0;
			new_msg.val3 = 0;
			break;
		case UART_CMD_OBJS:
			expected_bytes = 1;
			new_msg.val1 = 0;
			new_msg.val2 = 0;
			new_msg.val3 = 0;
			break;
		case UART_CMD_DIST:
			expected_bytes = 1;
			new_msg.val1 = 0;
			new_msg.val2 = 0;
			new_msg.val3 = 0;
			break;
		default:
			uart_sendResp(0x80, 0x01);
			return;
	}

	// printf("Decoded message to (%6.2f, %6.2f, %6.2f)\n", new_msg.val1, new_msg.val2, new_msg.val3);

	message.cmd = new_msg.cmd;
	message.val1 = new_msg.val1;
	message.val2 = new_msg.val2;
	message.val3 = new_msg.val3;
}


/**
 * @brief Encode an object to send to the Conductor
 * 
 * @param obj to encode
 * @param arr to write to
 * @param index to start writing at in arr
 */
static void encode_object(ObjectInfo_t obj, char arr[], int index) {
	int_to_bytes	(obj.num, 			arr, index);
	float_to_bytes	(obj.mp, 			arr, index+4);
	float_to_bytes	(obj.s_dist, 		arr, index+8);
	float_to_bytes	(obj.ir_dist, 		arr, index+12);
	float_to_bytes	(obj.len, 			arr, index+16);
	float_to_bytes	(obj.pos.x, 		arr, index+20);
	float_to_bytes	(obj.pos.y, 		arr, index+24);
	float_to_bytes	(obj.pos.a, 		arr, index+28);
	float_to_bytes	(obj.scan_pos.x, 	arr, index+32);
	float_to_bytes	(obj.scan_pos.y, 	arr, index+36);
	float_to_bytes	(obj.scan_pos.a, 	arr, index+40);
}
