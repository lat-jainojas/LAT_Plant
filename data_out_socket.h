
#include <sys/socket.h> // has all apis of socket programming

#include <netinet/in.h> // for inputting structures related to address

#define NUM_SOCKET_ARRAY_LNGTH 40

extern void data_out_socket_tcp_ip();
extern void v_send_data_to_client_via_tcp_int();
extern void v_send_data_to_client_via_tcp_float();
extern void v_data_out_socket_udp();
extern void v_data_out_socket_udp_test();

extern float data_out_socket_arr[NUM_SOCKET_ARRAY_LNGTH];



typedef struct
{

	 int connection_established;
	 int run_first_time;
	 int bind_succesfull;
	 int listen_succesfull;

	// create socket, client discriptor
	 int server_socket;
	 int client_socket;

	// specify an address for the socket
	 struct sockaddr_in server_address;
	 struct sockaddr_in client_address;

}struct_socket;


extern struct_socket s_tcp,s_udp;
