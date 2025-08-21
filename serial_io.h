#ifndef SERIAL_COMM_H
#define SERIAL_COMM_H

#include <stdint.h>

int serial_open(const char *device, int baudrate);
int serial_send(int fd, const void *data, size_t len);
int serial_receive(int fd, void *buf, size_t maxlen);
void serial_close(int fd);

void serial_update_ring_buffer(void *data, size_t len);

typedef struct {
    int fd;
    uint8_t data_buffer[1024];
    int baudrate;
    uint8_t reset_buffer; // Flag to reset the buffer
    uint16_t head; // Head index for the ring buffer
    int data_recv_byte_counter; // Counter for received bytes

} S_SerialPort;

extern S_SerialPort serial0, serial1, serial2;

#endif
