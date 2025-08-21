#include <stdio.h>
#include <stdlib.h>
#include <sys/types.h>
#include <sys/socket.h> // has all apis of socket programming
#include <netinet/in.h> // for inputting structures related to address
#include <time.h>
#include "tcp_cient.h"
// create socket discriptor
static int network_socket;

// specify an address for the socket
static struct sockaddr_in server_address;
static char server_response[256];
static int connection_status = 0;
static int j = 0;
static float ideal_plane_state[15] = {0};
static int recv_successfull = 0;

void main()
{
	// tcp Client workfolw
	// Step 1 : Create socket and store it in discriptor, discriptor is unique integer that identifies that socket throughout the code

	// arguement first = domain of the socket,  this is internet socket , thus we will put Af_inet, a constant defined in one of the header files
	// arg 2 = type of socket ,SOCK_STREAM means making TCP socket, SOCK_DGRAM mean we are making udp socket
	//  arg 3 = type of protocol of 2nd arguement, so TCP might have different version, so gie 0 means use default version
	network_socket = socket(AF_INET, SOCK_STREAM, 0); // this creates network socket

	// step 2 : create connect from remote server, for that you need address, port of that server , this is where in.h helps as it has some structure of address that are to be used here.
	server_address.sin_family = AF_INET;   // this set family of address, like understnd what kind of address we are working with, so working with AF_INET kind of address
	server_address.sin_port = htons(9002); // specify port we want to connect to// htons changes integer port number to relevant data format which server_address structure understands
	// use port number that you know your operating system is not using already

	// step 3: define ip address of client
	server_address.sin_addr.s_addr = INADDR_ANY; // the s_addr holds the address// this INADDR_ANY is actually 0.0.0.0 already defined as shortcut for us in header files, if you define ip = "0.0.0.0", you again have to make data format compatible before directly filling in s_addr, so right thing to correctly data format is s_addr = inet_addr(ip)

	// step4: connect to remote server, this starts sending request to servers for accepting the request
	// arg 1 = actual socket number
	// arg 2 = server address , but again here you have to put in correct data format, so we have to tiype caast to sockaddr*, and as it requires to be tycaasted to pointer, so we have to pass pointer , hence &sverer_address
	// arg 3= size of address;
	connection_status = connect(network_socket, (struct sockaddr *)&server_address, sizeof(server_address));

	// printf("there was a error making a connection to the remote socket\n\n");

	// step 5: recv data from remote server, so we a  strinf to hold back values from from remote serer
	// arg1=socket name
	// arg 2 = buffer to fill data
	// arg 3 = size of buffer
	// arg 4 = flags, keep them zero default
	int i = 0;

	recv_successfull = recv(network_socket, &i, sizeof(i), 0);
	// delay_c(2000);
	if (recv_successfull == -1)
	{
		printf("received nothing\n");
	}
	else
	{
		printf("The server sent the data = %d\n", i);
	}

	while (1)
	{
		v_receive_states();
	}
	// recv(network_socket,&server_response,sizeof(server_response),0);
	// printf("The server sent the data = %s\n",server_response);

	// step 6 : close the socket , once you are communicating

	// close(network_socket);
}

void v_receive_states()
{
	recv_successfull = recv(network_socket, &ideal_plane_state, sizeof(ideal_plane_state), 0);
	float p = ideal_plane_state[3]*57.3f;
	float phi = ideal_plane_state[6]*57.3f;

	if (phi>2.0)
	{
	printf("p=%f, phi =%f\n");
	}

}