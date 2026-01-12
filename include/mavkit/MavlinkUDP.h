#ifndef MAVLINK_UDP_H
#define MAVLINK_UDP_H

#include <mavkit/MavMessengerInterface.h>
#include <thread>
#include <mutex>
#include <vector>
#include <string>
#include <arpa/inet.h>
#define BROADCAST_ADDRESS "255.255.255.255"
class MavlinkUDP : public MavMessengerInterface
{
public:
    //Client constructor
    MavlinkUDP(std::string local_ip, int local_port,std::string target_ip, int target_port,int deviceID);
    //Server constructor
    MavlinkUDP(int local_port);
    ~MavlinkUDP();

    static bool is_valid_ip(const char* ip);
    bool send_message(mavlink_message_t &msg);
    bool send_string(const std::string& msg);
    void append_listener(MavMessengerInterface* listener);
    void start();
    void join();
    mavlink_message_t call_msg;

private:
    std::thread *reading_thread;
    std::mutex mutex;
    std::vector<MavMessengerInterface*> listeners;
    void read_loop();

    int sock;
    struct sockaddr_in gcAddr;
    struct sockaddr_in localAddr;//new 2023-11-20
    std::thread *buffering_thread;
    int storage_pipe[2];
    int ID;//ÐÄÌøÖ¡Ê¹ÓÃ
    void bufferize();
    

};

//make in main.cpp
void recv_callback_udp(mavlink_message_t& msg);
void recv_callback_udp(std::string& msg);

#endif
