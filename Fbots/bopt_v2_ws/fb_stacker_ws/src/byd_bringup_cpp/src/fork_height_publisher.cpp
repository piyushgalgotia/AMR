#include <iostream>
#include <cstring>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#define NODE_ID 1
#define TPDO1_ID (0x180 + NODE_ID)

// change if your model differs
#define RESOLUTION_MM_PER_COUNT 0.037f

int main()
{
    int s;
    struct sockaddr_can addr;
    struct ifreq ifr;

    // Create socket
    s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) {
        perror("socket");
        return 1;
    }

    strcpy(ifr.ifr_name, "can0");
    ioctl(s, SIOCGIFINDEX, &ifr);

    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    // Filter only TPDO1 (0x181)
    struct can_filter rfilter[1];
    rfilter[0].can_id   = TPDO1_ID;
    rfilter[0].can_mask = CAN_SFF_MASK;

    setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));

    if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind");
        return 1;
    }

    std::cout << "Listening for TPDO1 (0x" << std::hex << TPDO1_ID << ")...\n";

    struct can_frame frame;

    while (true)
    {
        int nbytes = read(s, &frame, sizeof(frame));

        if (nbytes > 0 && frame.can_dlc == 4)
        {
            // little endian decode
            uint32_t counts =
                frame.data[0] |
                (frame.data[1] << 8) |
                (frame.data[2] << 16) |
                (frame.data[3] << 24);

            float height_mm = 2.0f * counts * RESOLUTION_MM_PER_COUNT;

            std::cout << "Counts: " << counts
                      << " | Height: " << height_mm << " mm\n";
        }
    }

    close(s);
    return 0;
}
