#include <iostream>
#include <cstring>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

int main()
{
    int s, nbytes;
    struct sockaddr_can addr;
    struct ifreq ifr;
    struct can_frame frame;
    struct can_filter rfilter[1];

    // Open socket for CAN communication
    s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    strcpy(ifr.ifr_name, "can1");
    ioctl(s, SIOCGIFINDEX, &ifr);
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    bind(s, (struct sockaddr *)&addr, sizeof(addr));

    // Set up CAN frame
    frame.can_id = 0x220;
    frame.can_dlc = 3;
    frame.data[0] = 0x11;
    frame.data[1] = 0x22;
    frame.data[2] = 0x33;

    // Set up filter to read messages only from a particular ID (0x456)
    rfilter[0].can_id = 0x220;
    rfilter[0].can_mask = CAN_SFF_MASK;
    setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));

    // // Write CAN frame
    // nbytes = write(s, &frame, sizeof(frame));
    // std::cout << "Wrote " << nbytes << " bytes to CAN bus." << std::endl;
    for (int i = 0; i < 100; i++){
    	// Read CAN frame
	    nbytes = read(s, &frame, sizeof(frame));
	    std::cout << "Read " << nbytes << " bytes from CAN bus." << std::endl;
	    std::cout << "CAN ID: " << std::hex << frame.can_id << std::endl;
	    std::cout << "CAN DLC: " << std::dec << frame.can_dlc << std::endl;  // Data Length Code
	    std::cout << "CAN data: ";
	    for (int i = 0; i < frame.can_dlc; i++)
	    {
	        std::cout << std::hex << static_cast<int>(frame.data[i]) << " ";
	    }
	    std::cout << std::endl;
	    // Combine data bytes 0 and 1 into a single number
	    uint16_t distance_fine_pdo = static_cast<uint16_t>((frame.data[1] << 8) | frame.data[0]);

	    std::cout << "distance_fine_pdo data: " << distance_fine_pdo << std::endl;

	    uint16_t steer_angle_pdo = static_cast<uint16_t>((frame.data[7] << 8) | frame.data[6]);

	    std::cout << "steer_angle_pdo data: " << steer_angle_pdo << std::endl;

        // Convert the combined data to decimal and store it in a variable
        uint16_t data_value = std::stoi(std::to_string(steer_angle_pdo));


        // Output the variable for verification
        std::cout << "Data value: " << std::dec << data_value << std::endl;


    }
    

    // Close socket
    close(s);

    return 0;
}
