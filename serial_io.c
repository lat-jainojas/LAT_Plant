#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <termios.h>
#include <errno.h>
#include "serial_io.h"

#include <sys/ioctl.h>
#include <stdio.h>

S_SerialPort serial0, serial1, serial2;


static speed_t get_baud(int baudrate) {
    switch (baudrate) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default: return B115200;
    }
}

// int serial_open(const char *device, int baudrate) {
//     int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
//     if (fd < 0) {
//         perror("open");
//         return -1;
//     }

//     struct termios options;
//     if (tcgetattr(fd, &options) != 0) {
//         perror("tcgetattr");
//         close(fd);
//         return -1;
//     }

//     // Set baud rate
//     speed_t speed = get_baud(baudrate);
//     cfsetispeed(&options, speed);
//     cfsetospeed(&options, speed);

//     // Raw mode config
//     options.c_cflag |= (CLOCAL | CREAD);
//     options.c_cflag &= ~CSIZE;
//     options.c_cflag |= CS8;
//     options.c_cflag &= ~PARENB;
//     options.c_cflag &= ~CSTOPB;
//     options.c_cflag &= ~CRTSCTS;

//     options.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
//     options.c_oflag &= ~OPOST;
//     options.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);

//     tcflush(fd, TCIFLUSH);

//     if (tcsetattr(fd, TCSANOW, &options) != 0) {
//         perror("tcsetattr");
//         close(fd);
//         return -1;
//     }

//     return fd;
// }

int serial_open(const char *device, int baudrate) {
    // open non-blocking first to avoid hanging on tcgetattr if device is chatty
    int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { perror("open"); return -1; }

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) { perror("tcgetattr"); close(fd); return -1; }

    // start from raw, then tweak
    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);   // enable receiver, ignore modem ctrl
    tio.c_cflag &= ~CRTSCTS;           // no HW flow control

    // no SW flow control
    tio.c_iflag &= ~(IXON | IXOFF | IXANY);

    // 8N1 already set by cfmakeraw, but for clarity:
    tio.c_cflag &= ~PARENB;
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;

    // set baud
    speed_t sp = get_baud(baudrate);
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);

    // --- choose ONE of these policies ---

    // (A) Non-blocking style: return at most every 100 ms with what’s available
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 1;   // 0.1 s units → 100 ms

    // (B) Strict blocking on at least 1 byte (uncomment if you prefer)
    // tio.c_cc[VMIN]  = 1;
    // tio.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tio) != 0) { perror("tcsetattr"); close(fd); return -1; }

    // clear O_NONBLOCK if you want blocking read() semantics
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);

    // assert DTR/RTS (some boards need this)
    int mctl;
    if (ioctl(fd, TIOCMGET, &mctl) == 0) {
        mctl |= TIOCM_DTR | TIOCM_RTS;
        ioctl(fd, TIOCMSET, &mctl);
    }

    // flush any junk the kernel queued before settings applied
    tcflush(fd, TCIFLUSH);

    return fd;
}


int serial_send(int fd, const void *data, size_t len) {
    ssize_t n = write(fd, data, len);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return 0; // Would block
        perror("write");
        return -1;
    }
    return n;
}

int serial_receive(int fd, void *buf, size_t maxlen) {
    ssize_t n = read(fd, buf, maxlen);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return 0; // No data available
        perror("read");
        return -1;
    }
    return n;
}

void serial_close(int fd) {
    close(fd);
}

