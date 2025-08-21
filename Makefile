#PHONY: log clean srl

CFLAGS= -g -w 
CC=gcc
#LD=ld

INCLUDE := .

#SRL_SRC := srl_io.c main_rx.c rt.c
PLANT_SRC := *.c
LOGGER_SRC := log/logger.c 
#SDLOGGER_SRC := ../sdcard_decoder/log_decoder.c
DATA_OUT_SOCKET_TCP_IP_SRC  := data_out_socket/tcp_cient.c

#SRL_OBJ := $(SRL_SRC:.c=.o)
#LOGGER_OBJ := $(LOGGER_SRC:.c=.o)

#%.o : %.c
#	$(CC) $(CFLAGS) -I$(INCLUDE) $< -c -o $@

all: plant logger

plant: 
#	$(CC) $(SRL_OBJ) -o $@ -lrt -lc -lpthread -lm -nostartfiles
	$(CC) $(PLANT_SRC) -o $@ -lrt -lc -lpthread -lm -g -w -fno-builtin -I. -lrt

logger: 
	$(CC) $(LOGGER_SRC) -o logger -lc -g -lrt
	
socket_out:
	$(CC) $(DATA_OUT_SOCKET_TCP_IP_SRC) -o socket_out -lc -g -lm -lrt
	
clean: 
	-rm -f plant logger socket_out *.o
