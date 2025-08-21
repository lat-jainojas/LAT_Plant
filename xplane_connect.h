
//do not delete this file this library kept for the xplane connect/ xplane HIL communication

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <stdarg.h>
#include <sys/types.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#define PORT 49007	//plant will receive the data on this port
#define IPXPL "127.0.0.1"  //"192.168.75.126"

typedef struct xpcSocket
{
	unsigned short port;

	// X-Plane IP and Port
	char xpIP[16];
	unsigned short xpPort;

	int sock;

} XPCSocket;

typedef enum
{
	XPC_WYPT_ADD = 1,
	XPC_WYPT_DEL = 2,
	XPC_WYPT_CLR = 3
} WYPT_OP;

typedef enum
{
	XPC_VIEW_FORWARDS = 73,
	XPC_VIEW_DOWN,
	XPC_VIEW_LEFT,
	XPC_VIEW_RIGHT,
	XPC_VIEW_BACK,
	XPC_VIEW_TOWER,
	XPC_VIEW_RUNWAY,
	XPC_VIEW_CHASE,
	XPC_VIEW_FOLLOW,
	XPC_VIEW_FOLLOWWITHPANEL,
	XPC_VIEW_SPOT,
	XPC_VIEW_FULLSCREENWITHHUD,
	XPC_VIEW_FULLSCREENNOHUD,
} VIEW_TYPE;


XPCSocket openUDP(const char *xpIP);
XPCSocket aopenUDP(const char *xpIP, unsigned short xpPort, unsigned short port);


void closeUDP(XPCSocket sock);


int setCONN(XPCSocket* sock, unsigned short port);

int pauseSim(XPCSocket sock, char pause);

int readDATA(XPCSocket sock, float data[][9], int rows);

int sendDATA(XPCSocket sock, float data[][9], int rows);

void v_custom_send_dref(XPCSocket sock, const char drefs[], float value);

int sendDREF(XPCSocket sock, const char* dref, float value[], int size);

int sendDREFs(XPCSocket sock, const char* drefs[], float* values[], int sizes[], int count);

int getDREF(XPCSocket sock, const char* dref, float values[], int* size);

int getDREFs(XPCSocket sock, const char* drefs[], float* values[], unsigned char count, int sizes[]);

int getPOSI(XPCSocket sock, float values[7], char ac);

int sendPOSI(XPCSocket sock, double values[], int size, char ac);

int getCTRL(XPCSocket sock, float values[7], char ac);

int sendCTRL(XPCSocket sock, float values[], int size, char ac);

int sendTEXT(XPCSocket sock, char* msg, int x, int y);

int sendVIEW(XPCSocket sock, VIEW_TYPE view);

int sendWYPT(XPCSocket sock, WYPT_OP op, float points[], int count);

void printError(char *functionName, char *format, ...)
{
	va_list args;
	va_start(args, format);

	printf("[%s] ERROR: ", functionName);
	vprintf(format, args);
	printf("\n");

	va_end(args);
}




/*****************************************************************************/
/****                       Low Level UDP functions                       ****/
/*****************************************************************************/
XPCSocket openUDP(const char *xpIP)
{
	return aopenUDP(xpIP, PORT, 0);
}

XPCSocket aopenUDP(const char *xpIP, unsigned short xpPort, unsigned short port)
{
	XPCSocket sock;

	// Setup Port
	struct sockaddr_in recvaddr;
	recvaddr.sin_family = AF_INET;
	recvaddr.sin_addr.s_addr = INADDR_ANY;
	recvaddr.sin_port = htons(port);

	// Set X-Plane Port and IP
	if (strcmp(xpIP, "localhost") == 0)
	{
		xpIP = IPXPL;
	}
	strncpy(sock.xpIP, xpIP, 16);
	sock.xpPort = xpPort == 0 ? PORT : xpPort;


	if ((sock.sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)) == -1)
	{
		printError("OpenUDP", "Socket creation failed");
		exit(EXIT_FAILURE);
	}
	if (bind(sock.sock, (struct sockaddr*)&recvaddr, sizeof(recvaddr)) == -1)
	{
		printError("OpenUDP", "Socket bind failed");
		exit(EXIT_FAILURE);
	}

	// Set timeout to 100ms-if value is 250000;
	// Set timeout to 25us-if value is 25;

	struct timeval timeout;
	timeout.tv_sec = 0;
	timeout.tv_usec = 25;

	if (setsockopt(sock.sock, SOL_SOCKET, SO_RCVTIMEO, (char*)&timeout, sizeof(timeout)) < 0)
	{
		printError("OpenUDP", "Failed to set timeout");
	}
	return sock;
}

void closeUDP(XPCSocket sock)
{

	int result = close(sock.sock);

	if (result < 0)
	{
		printError("closeUDP", "Failed to close socket");
		exit(EXIT_FAILURE);
	}
}

/// Sends the given data to the X-Plane plugin.
///
/// \param sock   The socket to use to send the data.
/// \param buffer A pointer to the data to send.
/// \param len    The number of bytes to send.
/// \returns      If an error occurs, a negative number. Otehrwise, the number of bytes sent.
int sendUDP(XPCSocket sock, char buffer[], int len)
{
	// Preconditions
	if (len <= 0)
	{
		printError("sendUDP", "Message length must be positive.");
		return -1;
	}

	// Set up destination address
	struct sockaddr_in dst;
	dst.sin_family = AF_INET;
	dst.sin_port = htons(sock.xpPort);
	inet_pton(AF_INET, sock.xpIP, &dst.sin_addr.s_addr);

	int result = sendto(sock.sock, buffer, len, 0, (const struct sockaddr*)&dst, sizeof(dst));
	if (result < 0)
	{
		printError("sendUDP", "Send operation failed.");
		return -2;
	}
	if (result < len)
	{
		printError("sendUDP", "Unexpected number of bytes sent.");
	}
	return result;
}

/// Reads a datagram from the specified socket.
///
/// \param sock   The socket to read from.
/// \param buffer A pointer to the location to store the data.
/// \param len    The number of bytes to read.
/// \returns      If an error occurs, a negative number. Otehrwise, the number of bytes read.
int readUDP(XPCSocket sock, char buffer[], int len)
{
#ifdef _WIN32
	// Windows readUDP needs the select command- minimum timeout is 1ms.
	// Without this playback becomes choppy

	// Definitions
	FD_SET stReadFDS;
	FD_SET stExceptFDS;

	// Setup for Select
	FD_ZERO(&stReadFDS);
	FD_SET(sock.sock, &stReadFDS);
	FD_ZERO(&stExceptFDS);
	FD_SET(sock.sock, &stExceptFDS);

	struct timeval tv;
	tv.tv_sec = 0;
	tv.tv_usec = 100000;

	// Select Command
	int status = select(-1, &stReadFDS, (FD_SET*)0, &stExceptFDS, &tv);
	if (status < 0)
	{
		printError("readUDP", "Select command error");
		return -1;
	}
	if (status == 0)
	{
		// No data
		return 0;
	}
	status = recv(sock.sock, buffer, len, 0);
#else
	// For apple or linux-just read - will timeout in 0.5 ms
	int status = (int)recv(sock.sock, buffer, len, 0);
#endif
	if (status < 0)
	{
		printError("readUDP", "Error reading socket");
	}
	return status;
}
/*****************************************************************************/
/****                    End Low Level UDP functions                      ****/
/*****************************************************************************/

/*****************************************************************************/
/****                      Configuration functions                        ****/
/*****************************************************************************/
int setCONN(XPCSocket* sock, unsigned short port)
{
	// Set up command
	char buffer[32] = "CONN";
	memcpy(&buffer[5], &port, 2);

	// Send command
	if (sendUDP(*sock, buffer, 7) < 0)
	{
		printError("setCONN", "Failed to send command");
		return -1;
	}

	// Switch socket
	closeUDP(*sock);
	*sock = aopenUDP(sock->xpIP, sock->xpPort, port);

	// Read response
	int result = readUDP(*sock, buffer, 32);

	if (result <= 0)
	{
		printError("setCONN", "Failed to read response");
		return -2;
	}
	if (strncmp(buffer, "CONF", 4) == 0)
	{
		// Response received succesfully.
		return 0;
	}
	// Response incorrect
	return -3;
}

int pauseSim(XPCSocket sock, char pause)
{
	// Validte input
	if (pause < 0 || (pause > 2 && pause < 100) || (pause > 119 && pause < 200) || pause > 219)
	{
		printError("pauseSim", "Invalid argument: %i", pause);
		return -2;
	}

	// Setup command
	char buffer[6] = "SIMU";
	buffer[5] = pause;

	// Send command
	if (sendUDP(sock, buffer, 6) < 0)
	{
		printError("pauseSim", "Failed to send command");
		return -1;
	}
	return 0;
}
/*****************************************************************************/
/****                    End Configuration functions                      ****/
/*****************************************************************************/

/*****************************************************************************/
/****                    X-Plane UDP Data functions                       ****/
/*****************************************************************************/
int sendDATA(XPCSocket sock, float data[][9], int rows)
{
	// Preconditions
	// There are only 134 DATA rows in X-Plane. Realistically, clients probably
	// shouldn't be trying to set nearly this much data at once anyway.
	if (rows > 134)
	{
		printError("sendDATA", "Too many rows.");
		return -1;
	}

	// Setup command
	// 5 byte header + 134 rows * 9 values * 4 bytes per value => 4829 byte max length.
	char buffer[4829] = "DATA";
	int len = 5 + rows * 9 * sizeof(float);
	unsigned short step = 9 * sizeof(float);
    int i; // iterator
	for (i = 0; i < rows; i++)
	{
		buffer[5 + i * step] = (char)data[i][0];
		memcpy(&buffer[9 + i*step], &data[i][1], 8 * sizeof(float));
	}
	// Send command
	if (sendUDP(sock, buffer, len ) < 0)
	{
		printError("sendDATA", "Failed to send command");
		return -2;
	}
	return 0;
}

int readDATA(XPCSocket sock, float data[][9], int rows)
{
	// Preconditions
	// There are only 134 DATA rows in X-Plane. Realistically, clients probably
	// shouldn't be trying to read nearly this much data at once anyway.
	if (rows > 134)
	{
		printError("readDATA", "Too many rows.");
		// Read as much as we can anyway
		rows = 134;
	}

	// Read data
	char buffer[4829] = { 0 };
	int result = readUDP(sock, buffer, 4829);
	if (result <= 0)
	{
		printError("readDATA", "Failed to read from socket.");
		return -1;
	}
	// Validate data
	int readRows = (result - 5) / 36;
	if (readRows > rows)
	{
		printError("readDATA", "Read more rows than will fit in dataRef.");
	}
	else if (readRows < rows)
	{
		printError("readDATA", "Read fewer rows than expected.");
		// Copy as much data as we read anyway
		rows = readRows;
	}

	// Parse data
    int i; // iterator
	for (i = 0; i < rows; ++i)
	{
		data[i][0] = buffer[5 + i * 36];
		memcpy(&data[i][1], &buffer[9 + i * 36], 8 * sizeof(float));
	}
	return rows;
}
/*****************************************************************************/
/****                  End X-Plane UDP Data functions                     ****/
/*****************************************************************************/

/*****************************************************************************/
/****                          DREF functions                             ****/
/*****************************************************************************/
int sendDREF(XPCSocket sock, const char* dref, float value[], int size)
{
	return sendDREFs(sock, &dref, &value, &size, 1);
}

#pragma 
union {
    char bytes[4];
    float value;
} u;

void v_custom_send_dref(XPCSocket sock, const char drefs[], float value)
{
	int pos = 0;
    pos=509;

    char buffer[509];
    memset(buffer, 0x00, 509);
    memcpy(buffer, "DREF", 4);

    u.value = value;
    memcpy(&buffer[5], u.bytes, 4);
   //"sim/cockpit2/engine/actuators/throttle_ratio_all\00"
    int dreflen = strlen(drefs);
    memcpy(&buffer[9],drefs , strlen(drefs));
    
	sendUDP(sock,buffer, pos);
	//char buffer[65536] = "DREF";
}


int sendDREFs(XPCSocket sock, const char* drefs[], float* values[], int sizes[], int count)
{
	// Setup command
	// Max size is technically unlimited.
	unsigned char buffer[65536] = "DREF";
	int pos = 5;
    int i; // Iterator
	for (i = 0; i < count; ++i)
	{
		int drefLen = strnlen(drefs[i], 256);
		if (pos + drefLen + sizes[i] * 4 + 2 > 65536)
		{
			printError("sendDREF", "About to overrun the send buffer!");
			return -4;
		}
		if (drefLen > 255)
		{
			printError("sendDREF", "dref %d is too long. Must be less than 256 characters.", i);
			return -1;
		}
		if (sizes[i] > 255)
		{
			printError("sendDREF", "size %d is too big. Must be less than 256.", i);
			return -2;
		}
		// Copy dref to buffer
		buffer[pos++] = (unsigned char)drefLen;
		memcpy(buffer + pos, drefs[i], drefLen);
		pos += drefLen;

		// Copy values to buffer
		buffer[pos++] = (unsigned char)sizes[i];
		memcpy(buffer + pos, values[i], sizes[i] * sizeof(float));
		pos += sizes[i] * sizeof(float);
	}

	// Send command
	if (sendUDP(sock, buffer, pos) < 0)
	{
		printError("setDREF", "Failed to send command");
		return -3;
	}
	return 0;
}

int sendDREFRequest(XPCSocket sock, const char* drefs[], unsigned char count)
{
	// Setup command
	// 6 byte header + potentially 255 drefs, each 256 chars long.
	// Easiest to just round to an even 2^16.
	unsigned char buffer[65536] = "GETD";
	buffer[5] = count;
	int len = 6;
    int i; // iterator
	for (i = 0; i < count; ++i)
	{
		size_t drefLen = strnlen(drefs[i], 256);
		if (drefLen > 255)
		{
			printError("getDREFs", "dref %d is too long.", i);
			return -1;
		}
		buffer[len++] = (unsigned char)drefLen;
		strncpy(buffer + len, drefs[i], drefLen);
		len += drefLen;
	}
	// Send Command
	if (sendUDP(sock, buffer, len) < 0)
	{
		printError("getDREFs", "Failed to send command");
		return -2;
	}
	return 0;
}

int getDREFResponse(XPCSocket sock, float* values[], unsigned char count, int sizes[])
{
	unsigned char buffer[65536];
	int result = readUDP(sock, buffer, 65536);

    if (result < 0)
    {

        printError("getDREFs", "Read operation failed.");

        return -1;
    }

	if (result < 6)
	{
		printError("getDREFs", "Response was too short. Expected at least 6 bytes, but only got %d.", result);
		return -2;
	}
	if (buffer[5] != count)
	{
		printError("getDREFs", "Unexpected response size. Expected %d rows, got %d instead.", count, buffer[5]);
		return -3;
	}

	int cur = 6;
    int i; // Iterator
	for (i = 0; i < count; ++i)
	{
		int l = buffer[cur++];
		if (l > sizes[i])
		{
			printError("getDREFs", "values is too small. Row had %d values, only room for %d.", l, sizes[i]);
			// Copy as many values as we can anyway
			memcpy(values[i], buffer + cur, sizes[i] * sizeof(float));
		}
		else
		{
			memcpy(values[i], buffer + cur, l * sizeof(float));
			sizes[i] = l;
		}
		cur += l * sizeof(float);
	}
	return 0;
}

int getDREF(XPCSocket sock, const char* dref, float values[], int* size)
{
	return getDREFs(sock, &dref, &values, 1, size);
}

int getDREFs(XPCSocket sock, const char* drefs[], float* values[], unsigned char count, int sizes[])
{
	// Send Command
	int result = sendDREFRequest(sock, drefs, count);
	if (result < 0)
	{
		// A error ocurred while sending.
		// sendDREFRequest will print an error message, so just return.
		return -1;
	}

	// Read Response
	if (getDREFResponse(sock, values, count, sizes) < 0)
	{
		// A error ocurred while reading the response.
		// getDREFResponse will print an error message, so just return.
		return -2;
	}
	return 0;
}
/*****************************************************************************/
/****                        End DREF functions                           ****/
/*****************************************************************************/

/*****************************************************************************/
/****                          POSI functions                             ****/
/*****************************************************************************/
int getPOSI(XPCSocket sock, float values[7], char ac)
{
	// Setup send command
	unsigned char buffer[6] = "GETP";
	buffer[5] = ac;

	// Send command
	if (sendUDP(sock, buffer, 6) < 0)
	{
		printError("getPOSI", "Failed to send command.");
		return -1;
	}

	// Get response
	unsigned char readBuffer[34];
	int readResult = readUDP(sock, readBuffer, 34);
	if (readResult < 0)
	{
		printError("getPOSI", "Failed to read response.");
		return -2;
	}
	if (readResult != 34)
	{
		printError("getPOSI", "Unexpected response length.");
		return -3;
	}
    // TODO: change this to the 64-bit lat/lon/h

	// Copy response into values
	memcpy(values, readBuffer + 6, 7 * sizeof(float));
	return 0;
}

int sendPOSI(XPCSocket sock, double values[], int size, char ac)
{
	// Validate input
	if (ac < 0 || ac > 20)
	{
		printError("sendPOSI", "aircraft should be a value between 0 and 20.");
		return -1;
	}
	if (size < 1 || size > 7)
	{
		printError("sendPOSI", "size should be a value between 1 and 7.");
		return -2;
	}

	// Setup command
	unsigned char buffer[46] = "POSI";
	buffer[4] = 0xff; //Placeholder for message length
	buffer[5] = ac;
    int i; // iterator

	for (i = 0; i < 7; i++) // double for lat/lon/h
	{
		double val = -998;

		if (i < size)
		{
			val = values[i];
		}
		if (i < 3) /* lat/lon/h */
		{
			memcpy(&buffer[6 + i*8], &val, sizeof(double));
		}
		else /* attitude and gear */
		{
            float f = (float)val;
            memcpy(&buffer[18 + i*4], &f, sizeof(float));
		}
	}

	// Send Command
	if (sendUDP(sock, buffer, 46) < 0)
	{
		printError("sendPOSI", "Failed to send command");
		return -3;
	}
	return 0;
}
/*****************************************************************************/
/****                        End POSI functions                           ****/
/*****************************************************************************/

/*****************************************************************************/
/****                          CTRL functions                             ****/
/*****************************************************************************/
int getCTRL(XPCSocket sock, float values[7], char ac)
{
	// Setup send command
	unsigned char buffer[6] = "GETC";
	buffer[5] = ac;

	// Send command
	if (sendUDP(sock, buffer, 6) < 0)
	{
		printError("getCTRL", "Failed to send command.");
		return -1;
	}

	// Get response
	unsigned char readBuffer[31];
	int readResult = readUDP(sock, readBuffer, 31);
	if (readResult < 0)
	{
		printError("getCTRL", "Failed to read response.");
		return -2;
	}
	if (readResult != 31)
	{
		printError("getCTRL", "Unexpected response length.");
		return -3;
	}

	// Copy response into values
	memcpy(values, readBuffer + 5, 4 * sizeof(float));
	values[4] = readBuffer[21];
	values[5] = *((float*)(readBuffer + 22));
	values[6] = *((float*)(readBuffer + 27));
	return 0;
}

int sendCTRL(XPCSocket sock, float values[], int size, char ac)
{
	// Validate input
	if (ac < 0 || ac > 20)
	{
		printError("sendCTRL", "aircraft should be a value between 0 and 20.");
		return -1;
	}
	if (size < 1 || size > 7)
	{
		printError("sendCTRL", "size should be a value between 1 and 7.");
		return -2;
	}

	// Setup Command
	// 5 byte header + 5 float values * 4 + 2 byte values
	unsigned char buffer[31] = "CTRL";
	int cur = 5;
    int i; // iterator
	for (i = 0; i < 6; i++)
	{
		float val = -998;

		if (i < size)
		{
			val = values[i];
		}
		if (i == 4)
		{
			buffer[cur++] = val == -998 ? -1 : (unsigned char)val;
		}
		else
		{
			*((float*)(buffer + cur)) = val;
			cur += sizeof(float);
		}
	}
	buffer[26] = ac;
	*((float*)(buffer + 27)) = size == 7 ? values[6]: -998;

	// Send Command
	if (sendUDP(sock, buffer, 31) < 0)
	{
		printError("sendCTRL", "Failed to send command");
		return -3;
	}
	return 0;
}
/*****************************************************************************/
/****                        End CTRL functions                           ****/
/*****************************************************************************/

/*****************************************************************************/
/****                        Drawing functions                            ****/
/*****************************************************************************/
int sendTEXT(XPCSocket sock, char* msg, int x, int y)
{
	if (msg == NULL)
	{
		msg = "";
	}
	size_t msgLen = strnlen(msg, 255);
	// Input Validation
	if (x < -1)
	{
		printError("sendTEXT", "x should be positive (or -1 for default).");
		// Technically, this should work, and may print something to the screen.
	}
	if (y < -1)
	{
		printError("sendTEXT", "y should be positive (or -1 for default).");
		// Negative y will never result in text being displayed.
		return -1;
	}
	if (msgLen > 255)
	{
		printError("sendTEXT", "msg must be less than 255 bytes.");
		return -2;
	}

	// Setup command
	// 5 byte header + 8 byte position + up to 256 byte message
	char buffer[269] = "TEXT";
	size_t len = 14 + msgLen;
	memcpy(buffer + 5, &x, sizeof(int));
	memcpy(buffer + 9, &y, sizeof(int));
	buffer[13] = (unsigned char)msgLen;
	strncpy(buffer + 14, msg, msgLen);

	// Send Command
	if (sendUDP(sock, buffer, len) < 0)
	{
		printError("sendTEXT", "Failed to send command");
		return -3;
	}
	return 0;
}

int sendWYPT(XPCSocket sock, WYPT_OP op, float points[], int count)
{
	// Input Validation
	if (op < XPC_WYPT_ADD || op > XPC_WYPT_CLR)
	{
		printError("sendWYPT", "Unrecognized operation.");
		return -1;
	}
	if (count > 255)
	{
		printError("sendWYPT", "Too many points. Must be less than 256.");
		return -2;
	}

	// Setup Command
	// 7 byte header + 12 bytes * count
	char buffer[3067] = "WYPT";
	buffer[5] = (unsigned char)op;
	buffer[6] = (unsigned char)count;
	size_t ptLen = sizeof(float) * 3 * count;
	memcpy(buffer + 7, points, ptLen);

	// Send Command
	if (sendUDP(sock, buffer, 7 + 12 * count) < 0)
	{
		printError("sendWYPT", "Failed to send command");
		return -2;
	}
	return 0;
}
/*****************************************************************************/
/****                      End Drawing functions                          ****/
/*****************************************************************************/

/*****************************************************************************/
/****                          View functions                             ****/
/*****************************************************************************/
int sendVIEW(XPCSocket sock, VIEW_TYPE view)
{
	// Validate Input
	if (view < XPC_VIEW_FORWARDS || view > XPC_VIEW_FULLSCREENNOHUD)
	{
		printError("sendVIEW", "Unrecognized view");
		return -1;
	}

	// Setup Command
	char buffer[9] = "VIEW";
	*((int*)(buffer + 5)) = view;

	// Send Command
	if (sendUDP(sock, buffer, 9) < 0)
	{
		printError("sendVIEW", "Failed to send command");
		return -2;
	}
	return 0;
}
/*****************************************************************************/
/****                        End View functions                           ****/
/*****************************************************************************/





