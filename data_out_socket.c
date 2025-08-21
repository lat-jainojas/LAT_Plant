#include <stdio.h>
#include <stdlib.h>
#include <sys/types.h>
#include <sys/socket.h> // has all apis of socket programming

#include <netinet/in.h> // for inputting structures related to address
#include "plant.h"
#include "data_out_socket.h"

struct_socket s_tcp,s_udp;

// data to be sent to client
static char server_message[256]="You have reached the server";
static char mess_rec[8] = "i m hot";
float data_out_socket_arr[NUM_SOCKET_ARRAY_LNGTH] = {0};

void data_out_socket_tcp_ip()
{

	//Tcp server workflow

	//Bind ip and port of server, similar to connect

	//listen function allows us to listen for connection, that whether any other socket is trying to connect to us

	//accept function that allow us to get accept the socket connection, which then allows us to execute rec and send functions at both sides

	if (s_tcp.run_first_time ==0)
	{
		// Step 1 : Create socket and store it in discriptor, discriptor is unique integer that identifies that socket throughout the code
		//arguement 1 = domain of the socket,  this is internet socket , thus we will put AF_INET, a constant defined in one of the header files
		//arg 2 = type of socket ,SOCK_STREAM means making TCP socket, SOCK_DGRAM mean we are making udp socket
		// arg 3 = type of protocol of 2nd arguement, so TCP might have different version, so give 0 means use default version
		s_tcp.server_socket = socket(AF_INET,SOCK_STREAM,0);// this creates network socket


		//step 2 : create connect from remote server, for that you need address, port of that server , this is where in.h helps as it has some structure of address that are to be used here.
		s_tcp.server_address.sin_family = AF_INET; // this set family of address, like understnd what kind of address we are working with, so working with AF_INET kind of address
		s_tcp.server_address.sin_port = htons(9002);// specify port we want to connect to// htons changes integer port number to relevant data format which s_tcp.server_address structure understands
		// use port number that you know your operating system is not using already


		//step 3: define ip address of server
		s_tcp.server_address.sin_addr.s_addr = INADDR_ANY;// the s_addr holds the address// this INADDR_ANY is actually 0.0.0.0 already defined as shortcut for us in header files, if you define ip = "0.0.0.0", you again have to make data format compatible before directly filling in s_addr, so right thing to correctly data format is s_addr = inet_addr(ip)


		//step 4: call bind function
		s_tcp.bind_succesfull = bind(s_tcp.server_socket,(struct sockaddr*)&s_tcp.server_address,sizeof(s_tcp.server_address));

		s_tcp.run_first_time = 1;
		s_tcp.listen_succesfull = listen(s_tcp.server_socket,5);

		// accept will block code unless you get client socket
		s_tcp.client_socket = accept(s_tcp.server_socket,NULL,NULL);// arg 2 returned from client as structure address of cient , as we dont want it rightnow so we are have put NULL here

	}

	//step 5: call listen function
	//arg 1= socket name
	//arg_2 = backlog, how many connection can be waiting at one particular moment of time, you can use more then 1 for now


	//step 6: accept the connection from client,it will send its socket to you , store in clent_socket


	//step 7: send data to client
	//arg 1 = client socket we want to send data to

	v_send_data_to_client_via_tcp_int();

	//step 8 : close the socket , once you are done communicating

	//close(s_tcp.server_socket);

}



void v_send_data_to_client_via_tcp_int()
{
	int i=7;
	/*while (1)
	{
		send(s_tcp.client_socket,&i,sizeof(i),0);
		i=i+i;
		//send(s_tcp.client_socket,server_message,sizeof(server_message),0);
	}*/

	send(s_tcp.client_socket,&i,sizeof(i),0);

}

void v_send_data_to_client_via_tcp_float(float ideal_plane_state1[15])
{
	send(s_tcp.client_socket,&ideal_plane_state1,sizeof(ideal_plane_state1),0);
}


void v_data_out_socket_udp_test()
{
	double arr[2];
	arr[0]=1;
	arr[1]=2;
	if (s_udp.run_first_time ==0)
	{
		// fill socket descriptor
		s_udp.client_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		s_udp.server_address.sin_addr.s_addr = INADDR_ANY;
		s_udp.server_address.sin_family = AF_INET;
		s_udp.server_address.sin_port = htons(9003);
		s_udp.run_first_time = 1;
	}
	else
	{
		sendto(s_udp.client_socket, &arr, sizeof(arr), 0, (struct sockaddr *)&s_udp.server_address, sizeof(s_udp.server_address));
	}
}

void v_data_out_socket_udp()
{
	if (s_udp.run_first_time ==0)
	{
		// fill socket descriptor
		s_udp.client_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
		s_udp.server_address.sin_addr.s_addr = INADDR_ANY;
		s_udp.server_address.sin_family = AF_INET;
		s_udp.server_address.sin_port = htons(9003);
		s_udp.run_first_time = 1;
	}
	else
	{
		sendto(s_udp.client_socket, &data_out_socket_arr, sizeof(data_out_socket_arr), 0, (struct sockaddr *)&s_udp.server_address, sizeof(s_udp.server_address));
	}
}



