/**
 * @file uart.c
 * @authors Max Miller, Miles Davis
 * @date 10/07/2026
 */

#include "uart.h"

// Macros
#define BAUD_RATE 115200	// Given Baud rate of ESP32 UART chip 
#define CLOCK_RATE 16000000	// Clock speed of TM4C123 chip
#define DATA_BITS 0x3 		// 8-bit UART Word Length (page 916)
#define PARITY 0			// Disable parity


volatile char uart_flag;								// UART flag definition


// Internal variables
static volatile unsigned char raw_cmd[13]; 				// Array to build a full command byte-by-byte (Largest defined command is 13 bytes)
static volatile unsigned short raw_cmd_index = 0;		// Current index building command
static volatile unsigned short expected_bytes = 0;		// Stores how many bytes we're expecting based on the request type (0 if we're not reading a command)
static UART_Msg_t message;								// Stores the current message that we're waiting to read

// Functional prototypes
static void send_byte(char byte);
static void send_bytes(char* arr, int len);
static void send_position(Pos_t pos);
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
	
	GPIO_PORTB_AFSEL_R |= 0b00000011;		// enable alternate functions for PB0 and PB1
	SYSCTL_RCGCUART_R |= 0b10;				// enable clock UART1

	GPIO_PORTB_PCTL_R |= 0x11;				// Set PB0 to use pmc0 and PB1 to use pmc1

	GPIO_PORTB_DEN_R |= 0b00000011;			// Enable digital function on PB0 and PB1

	GPIO_PORTB_DIR_R &= ~(0b00000001);		// sets pb0 as input	(RX)
	GPIO_PORTB_DIR_R |= 0b0000010;			// sets pb1 as output	(TX)
	
	double f_brd;							// Float baud rate
    int    i_brd;							// Int baud rate

	// UART BAUD RATE: 	https://class.ece.iastate.edu/cpre288/resources/docs/Tiva_TM4C123GH6PM_datasheet.pdf#page=903
	f_brd = (double)CLOCK_RATE / (16.0 * BAUD_RATE);
    i_brd = (int)(f_brd);
    f_brd = (f_brd - i_brd) * 64 + 0.5;

	int line_ctrl = (DATA_BITS << 5) + (PARITY << 1);

	UART1_CTL_R &= ~0b1;				// disable UART1 (page 918)
    UART1_IBRD_R = i_brd;				// write integer portion of BRD to I-BRD
    UART1_FBRD_R = (int)f_brd;			// write fractional portion of BRD to F-BRD
    UART1_LCRH_R = line_ctrl;			// write serial communication parameters (page 916) * 8bit and no parity
    UART1_CC_R   = 0x0;					// use system clock as clock source (page 939) 
    UART1_CTL_R |= 0b1;					// enable UART1

    // Enable interrupts for receiving bytes through UART1
    UART1_IM_R |= 0b10000; //enable interrupt on receive - page 924

    // Find the NVIC enable register and bit responsible for UART1 in table 2-9
    // Note: NVIC register descriptions are found in chapter 3.4
    NVIC_EN0_R |= 0b1000000; //enable uart1 interrupts - page 104

    // Find the vector number of UART1 in table 2-9 ! UART1 is 22 from vector number page 104
    IntRegister(INT_UART1, uart_interrupt_handler); 	// give the micro controller the address of our interrupt handler
}


/**
 * @brief Get most recent command
 * 
 * @return command_id (0 if command isn't complete)
 */
int uart_update() {
	// If there's no new message, don't do anything
	if (!uart_flag) { return 0; }

	// Reset UART flag
	uart_flag = 0;

	// Decode command
	uart_decode();

	// Return the command ID
	return message.cmd;
}


/**
 * @brief Get the newest complete message
 * 
 * @return UART_Msg_t of most recent message
 */
UART_Msg_t uart_read() {
	return message;
}


// NOTE: All of the uart schemes are derived from the communication.md file in the docs folder

/**
 * @brief Uart send basic response (code and status)
 * 
 * @param cmd code
 * @param status 0x00 for success, 0x01 for failure
 */
void uart_sendResp(char cmd, char status) {
	send_byte(cmd);			// Send code
	send_byte(status);		// Send status
}


/**
 * @brief UART Send Current Position
 * 
 * @param pos to send over UART
 */
void uart_sendPos(Pos_t pos) {	
	// Write the command and status bytes
	send_byte(0x85);		// Send code
	send_byte(0x00);		// Send status

	send_position(pos);		// Send position info
}


/**
 * @brief UART Send Distance in Front
 *
 * @param dist distance (mm) from the front of the CyBot to the first object ahead
 */
void uart_sendDist(float dist) {
	// Write the command and status bytes
	send_byte(0x89);		// Send code
	send_byte(0x00);		// Send status

	// Build and send float
	char arr[4];
	float_to_bytes(dist, arr, 0);
	send_bytes(arr, 4);
}


/**
 * @brief UART Send Scan Objects
 * 
 * @param objs to send
 * @param len of objs array
 */
void uart_sendObjs(ObjectInfo_t objs[], int len) {
	send_byte(0x88);	    // Send Get Object response code
	send_byte(0x00);	    // Send success status

	// Send object count, least significant byte first
	send_byte(len & 0xFF);
	send_byte((len >> 8) & 0xFF);
	
	char arr[44];
	int i;

	// Encode each of the objects and send them over UART to the Conductor
	for (i = 0; i < len; i++) {
		encode_object(objs[i], arr, 0);

		send_bytes(arr, 44);
	}
} 


/**
 * @brief UART Send Obstacle
 * 
 * @param bumper that was triggered (0x01 for left, 0x02 for right, 0x03 for both)
 * @param pos of cybot where the bumper was triggered
 */
void uart_sendObst(char bumper, Pos_t pos) {
	send_byte(0x10);		// Send code
	send_byte(bumper);		// Send the bumper

	send_position(pos);		// Send the position
}


/**
 * @brief Send Auto Move Update
 * 
 * @param pos 
 */
void uart_sendAutoMove(Pos_t pos) {
	send_byte(0x11);			// Write code
	send_position(pos);			// Send position
}


/**
 * @brief Send Auto Scan Update
 * Very similar to uart_sendObjs except this one is sent preemptively instead of in response to a request from the conductor
 * 
 * @param objs 
 * @param len 
 */
void uart_sendAutoScan(ObjectInfo_t objs[], int len) {
	send_byte(0x12);				// Send Auto Scan Update code

	// Send object count, least significant byte first
	send_byte(len & 0xFF);
	send_byte((len >> 8) & 0xFF);
	
	char arr[44];
	int i;

	// Encode each object and send them
	for (i = 0; i < len; i++) {
		encode_object(objs[i], arr, 0);

		send_bytes(arr, 44);
	}
}


/**
 * @brief UART Send Border
 * 
 * @param type 0x01 for black, 0x02 for white
 * @param pos 
 */
void uart_sendBorder(char type, Pos_t pos) {
	// Write the command
	send_byte(0x13);

	// Write the type byte
	send_byte(type);
	
	// Send only x and y, not angle
	char arr[8];
	float_to_bytes(pos.x, arr, 0);
	float_to_bytes(pos.y, arr, 4);
	send_bytes(arr, 8);
}


/**
 * @brief UART send string
 * We can't just send the string directly anymore because 0x00 
 * doesn't mean the end of a string anymore in the uart scheme, 
 * so we have to determine length first.
 * 
 * @param data 
 */
void uart_sendStr(const char *data) {
	unsigned short c = 0;
	
	// First determine the length
	while(data[c] != '\0') { c++;}

	// Send code
	send_byte(0x14);

	send_byte(c & 0xFF);			// Send size bits 0 & 1
	send_byte((c >> 8) & 0xFF);		// Send size bits 2 & 3

	send_bytes(data, c);			// Send all the bytes in the string
}



/* ------------------- Internal Methods ------------------- */


/**
 * @brief Send a byte
 * 
 * @internal
 * 
 * @param byte 
 */
static void send_byte(char byte) {
	while((UART1_FR_R & 0x20) != 0);

	UART1_DR_R = byte;
}


/**
 * @brief Send a byte array
 * 
 * @internal
 * 
 * @param arr array
 * @param len length
 */
static void send_bytes(char* arr, int len) {
	int i;

	for (i = 0; i < len; i++) {
		send_byte(arr[i]);
	}
}


/**
 * @brief Send position by encoding all three floats then sending them in x,y,a order
 * 
 * @internal
 * 
 * @param pos to send
 */
static void send_position(Pos_t pos) {
	char arr[12];

	float_to_bytes(pos.x, arr, 0);
	float_to_bytes(pos.y, arr, 4);
	float_to_bytes(pos.a, arr, 8);

	send_bytes(arr, 12);
}


/**
 * @brief Takes first frame of command and sets expected_bytes to the appropriate value
 * 
 * @internal
 * 
 * @param c first byte of command
 */
static int read_cmd_frame(char* c) {
	switch (*c) {
		// For a "Move relative" command, we expect 3 bytes in the message
		case UART_CMD_MV_REL:
			expected_bytes = 3;
			break;
		
		// For a "Turn relative" command, we expect 3 bytes in the message
		case UART_CMD_TN_REL:
			expected_bytes = 3;
			break;

		// For a "move to" command, we expect 13 bytes in the message
		case UART_CMD_MV_TO:
			expected_bytes = 13;
			break;
		
		// For a "home" command, we expect 1 bytes in the message
		case UART_CMD_HOME:
			expected_bytes = 1;
			break;

		// For a "get position" command, we expect 1 bytes in the message
		case UART_CMD_POS:
			expected_bytes = 1;
			break;
		
		// For a "start mapping" command, we expect 1 bytes in the message
		case UART_CMD_MAP:
			expected_bytes = 1;
			break;

		// For a "get objects" command, we expect 1 bytes in the message
		case UART_CMD_OBJS:
			expected_bytes = 1;
			break;

		// For a "get distance ahead" command, we expect 1 bytes in the message
		case UART_CMD_DIST:
			expected_bytes = 1;
			break;

		// For a "mission done" command, we expect 1 bytes in the message
		case UART_CMD_DONE:
			expected_bytes = 1;
			break;

		// For an undefined command, we expect 0 bytes in the message and return 0 for an invalid message
		default:
			expected_bytes = 0;
			return 0;
	}

	// Successfully loaded expected_bytes
	return 1;
}


/**
 * @brief 	Handle UART frame
 * 			saving it to the appropriate internal state vars
 * 
 * @pre UART1_FR_R & 0x10 != 0
 * 
 * @internal
 * 
 * @return char representing the received frame
 */
static char receive(void) {
	static char byte;

	// Always read the byte (only once), so the receive interrupt clears even if we drop it
	uint32_t data = UART1_DR_R;

	// If we already have a pending command, drop this byte
	if (uart_flag) return 0;

	// If there's an error, don't attempt to receive
	if (data & 0b111100000000) {
		// Reset state
		raw_cmd_index = 0;
		expected_bytes = 0;
		return 0;
	}

	byte = (char)(data & 0xFF);

	// If we should be receiving a command, then read in the frame
	// If it's not a valid command id (like the Conductor's 0x9X acks), then ignore it
	if (raw_cmd_index == 0 && !read_cmd_frame(&byte)) {
		return 0;
	}

	// Set the message byte at the current index, and then increment raw_cmd_index
	raw_cmd[raw_cmd_index++] = byte;

	// If we have read in everything we expected in the message,
	// Raise the uart flag and reset the command index
	if (raw_cmd_index >= expected_bytes) {
		uart_flag = 1;
		raw_cmd_index = 0;
	}

	// Return the byte we wrote the the raw_cmd
	return byte;
}


/**
 * @brief Handles UART interrupt event
 * 
 * @internal
 */
static void uart_interrupt_handler() {
	// Check the Masked Interrup Status
	// If the interrupt isn't for our UART instance, ignore it
	if ((UART1_MIS_R & 0b10000) == 0) {
		return;
	}

	// Handle the data
	receive();
	
	// Clear the receive interrupt (ICR is write-1-to-clear)
	UART1_ICR_R = 0b10000;

}


/**
 * @brief Convert bytes in array from Conductor to a float
 * 
 * @internal
 * 
 * @param arr of bytes (chars)
 * @param index of the start of the float
 * @return float 
 */
static float bytes_to_float(const volatile unsigned char* arr, int index) {
	// Floats come least significant byte first, so the last byte is the most significant
	uint32_t temp = ((uint32_t)arr[index+3] << 24) |
                    ((uint32_t)arr[index+2] << 16) |
                    ((uint32_t)arr[index+1] << 8)  |
                    ((uint32_t)arr[index]);

	float result;
	memcpy(&result, &temp, sizeof(result));	// Copy the data in the bytes into the float

	return result;
}

/**
 * @brief Convert float to a byte array to send to the conductor
 * 
 * @internal
 * 
 * @param float of the start of the float
 * @param arr array to write to
 * @param index start position to write to
 */
static void float_to_bytes(float f, char* arr, int index) {
	// The TM4C is little-endian, so the bytes are already least significant first
	memcpy(&arr[index], &f, sizeof(float));
}


/**
 * @brief Convert bytes to signed short
 * 
 * @internal
 * 
 * @param arr array to read from
 * @param index start position to read from
 * @return signed short 
 */
static signed short bytes_to_short(const volatile unsigned char* arr, int index) {
	// Shorts come least significant byte first
	return (signed short)(((unsigned short)arr[index + 1] << 8) | arr[index]);
}


/**
 * @brief Convert int to a byte array to send to the conductor
 * 
 * @internal
 * 
 * @param i is the int to write
 * @param arr array to write to
 * @param index start position to write to
 */
static void int_to_bytes(int i, char* arr, int index) {
	// The TM4C is little-endian, so the bytes are already least significant first
	memcpy(&arr[index], &i, sizeof(int));
}


/**
 * @brief Decode command and store it in the static message variable
 * @pre uart_flag == 1
 * 
 * @internal
 */
static void uart_decode() {
	// Create a static var that goes with the decode method to prevent an interrupt from generating multiple of these.
	static UART_Msg_t new_msg;

	// The first byte is always the command id, so go ahead and write that
	new_msg.cmd = raw_cmd[0];

	// Reset command values
	new_msg.val1 = 0;
	new_msg.val2 = 0;
	new_msg.val3 = 0;

	// Switch based on the command id
	// Based off of the communication documentation
	switch (new_msg.cmd) {

		// "Move Relative" format: [0x01] [Distance in mm (signed short)]
		case UART_CMD_MV_REL:
			new_msg.val1 = bytes_to_short(raw_cmd, 1);
			break;

		// "Turn Relative" format: [0x02] [Turn in degrees (signed short)]
		case UART_CMD_TN_REL:
			new_msg.val1 = bytes_to_short(raw_cmd, 1);
			break;

		// "Move to" format: [0x03] [X (float)] [Y (float)] [HEADING (float)]
		case UART_CMD_MV_TO:
			new_msg.val1 = bytes_to_float(raw_cmd, 1);
			new_msg.val2 = bytes_to_float(raw_cmd, 5);
			new_msg.val3 = bytes_to_float(raw_cmd, 9);
			break;

		// "Go Home" doesn't have any values to decode 
		case UART_CMD_HOME:
			break;

		// "Get Position" doesn't have any values to decode 
		case UART_CMD_POS:
			break;

		// "Start Mapping" doesn't have any values to decode 
		case UART_CMD_MAP:
			break;
		
		// "Get Objects" doesn't have any values to decode 
		case UART_CMD_OBJS:
			break;

		// "Distance Ahead" doesn't have any values to decode 
		case UART_CMD_DIST:
			break;

		// "Show Done" doesn't have any values to decode 
		case UART_CMD_DONE:
			break;

		// Default send the failure response
		default:
			uart_sendResp(0x80, 0x01);
			return;
	}

	// Set the current message to be the loaded message once we're done decoding
	message.cmd = new_msg.cmd;
	message.val1 = new_msg.val1;
	message.val2 = new_msg.val2;
	message.val3 = new_msg.val3;
}


/**
 * @brief Encode an object to send to the Conductor
 * 
 * @internal
 * 
 * @param obj to encode
 * @param arr to write to
 * @param index to start writing at in arr
 */
static void encode_object(ObjectInfo_t obj, char arr[], int index) {
	/*
		Object encoding format
		- num 		= 4-byte signed integer
		- mp 		= 4-byte signed float
		- s_dist 	= 4-byte signed float
		- ir_dist 	= 4-byte signed float
		- len 		= 4-byte signed float
		- pos		= three 4-byte signed floats
		- scan_pos	= three 4-byte signed floats
	*/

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
