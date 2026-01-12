#include <mavkit/MavlinkUDP.h>
#include <stdexcept>
#include <iostream>
#include <unistd.h>
#include <fcntl.h>
#include <sys/time.h>
#include <errno.h>

//----------------------------------------------------------------------------//
MavlinkUDP::MavlinkUDP(std::string local_ip, int local_port,std::string target_ip,int target_port,int deviceID)
: reading_thread(NULL),
  buffering_thread(NULL),
 ID(deviceID)
{
    int result = pipe(storage_pipe);
    
    if(result == -1)
        throw std::logic_error(std::string("cannot open internal pipe for fast buffering: ") + strerror(errno));

    if(target_port < 0 || target_port > 65535)
        throw std::logic_error(std::string("Port outside range."));

    sock = socket(AF_INET, SOCK_DGRAM, 0);

    // 设置套接字选项，允许接收广播消息
    int enableBroadcast = 1;
    if (setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &enableBroadcast, sizeof(enableBroadcast)) == -1) {
        throw std::logic_error(std::string("Failed to set SO_BROADCAST option"));
       
    }
    //bind localAddr
    memset(&localAddr, 0, sizeof(struct sockaddr_in));
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(local_port);
    //localAddr.sin_addr.s_addr = inet_addr(local_ip.c_str());
    localAddr.sin_addr.s_addr = htonl(INADDR_ANY);

    // 绑定本地地址
    int bindResult = bind(sock, (struct sockaddr*)&localAddr, sizeof(struct sockaddr_in));
    if (bindResult == -1) {
        throw std::logic_error(std::string("Failed to bind local address: ") + strerror(errno));
         perror("Failed to bind socket");
    }


    
    memset(&gcAddr, 0, sizeof(struct sockaddr_in));
    gcAddr.sin_family = AF_INET;
    gcAddr.sin_port = htons(target_port);
    gcAddr.sin_addr.s_addr = inet_addr(target_ip.c_str());

    std::cout << "to " << target_ip << ":" << target_port << std::endl;
    
        reading_thread = new std::thread(&MavlinkUDP::read_loop, this);
        buffering_thread = new std::thread(&MavlinkUDP::bufferize, this);
    }
//----------------------------------------------------------------------------//
MavlinkUDP::MavlinkUDP(int local_port)
: reading_thread(NULL),
  buffering_thread(NULL)
{
    int result = pipe(storage_pipe);
    if(result == -1)
        throw std::logic_error(std::string("cannot open internal pipe for fast buffering: ") + strerror(errno));

    if(local_port < 0 || local_port > 65535)
        throw std::logic_error(std::string("Port outside range."));

    struct sockaddr_in locAddr;
    memset(&locAddr, 0, sizeof(struct sockaddr_in));
    locAddr.sin_family = AF_INET;
    locAddr.sin_port = htons(local_port);
    locAddr.sin_addr.s_addr = htonl(INADDR_ANY);

    //bind socket to local_port
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if(bind(sock,(struct sockaddr *)&locAddr, sizeof(struct sockaddr)) == -1)
    {
        close(sock);
        throw std::logic_error(std::string("error bind failed: ") + strerror(errno));
    }

    //make socket non blocking
    if (fcntl(sock, F_SETFL, FASYNC) < 0)
    {
        close(sock);
        throw std::logic_error(std::string("error setting nonblocking: ") + strerror(errno));
    }

    std::cout << "from " << inet_ntoa(locAddr.sin_addr) << ":" << local_port << std::endl;

    reading_thread = new std::thread(&MavlinkUDP::read_loop, this);
    buffering_thread = new std::thread(&MavlinkUDP::bufferize, this);
}
//----------------------------------------------------------------------------//
MavlinkUDP::~MavlinkUDP()
{
    close(sock);
    close(storage_pipe[0]);
    close(storage_pipe[1]);
    //TODO stop bufferize thread
}
//----------------------------------------------------------------------------//
bool MavlinkUDP::is_valid_ip(const char* ip)
{
    char* dst[INET_ADDRSTRLEN];
    return inet_pton(AF_INET, ip, dst) == 1;
}
//----------------------------------------------------------------------------//
void MavlinkUDP::append_listener(MavMessengerInterface* listener)
{
    if(listener != NULL)
        listeners.push_back(listener);
}
//----------------------------------------------------------------------------//
void MavlinkUDP::start()
{
    if(reading_thread == NULL && buffering_thread == NULL)
    {
        reading_thread = new std::thread(&MavlinkUDP::read_loop, this);
        buffering_thread = new std::thread(&MavlinkUDP::bufferize, this);
    }
}
//----------------------------------------------------------------------------//
void MavlinkUDP::join()
{
    reading_thread->join();
}
//----------------------------------------------------------------------------//



// void MavlinkUDP::read_loop()
// {
//     size_t length = 256;
//     uint8_t buffer[length];
//     mavlink_status_t status;
//     mavlink_message_t msg;
//     while(true)
//     {
//         ssize_t nb_read = read(storage_pipe[0], buffer, length);
//         if(nb_read == -1)
//             throw std::logic_error("Unable to read from storage pipe.");

//         for(int i=0;i<nb_read;i++)
//         {
//             if(mavlink_parse_char(MAVLINK_COMM_0, buffer[i], &msg, &status))
//             {
//                 std::vector<MavMessengerInterface*>::iterator it = listeners.begin();
//                 for(;it != listeners.end();++it)
//                 {
//                     (*it)->send_message(msg);
//                 }
//             }
//         }
//     }
// }


void MavlinkUDP::read_loop()
{
    size_t length = 256;
    char buffer[length];
    mavlink_status_t status;
    mavlink_message_t msg;
    std::string msg_string = "";
	bool start_rx = false;
    bool is_parsing = false;
    std::string parsed_data = "";
    while(true)
    {
        ssize_t nb_read = read(storage_pipe[0], buffer, length);//pipe communication

        if(nb_read == -1)
            throw std::logic_error("Unable to read from storage pipe.");
        std::string received_data(buffer, nb_read);
         for (int i = 0; i < received_data.size(); i++)
        {
            //处理接收到的数据
            if (i < received_data.size() - 1 && received_data[i] == '5' && received_data[i + 1] == '5'&&received_data[i+2]=='0'&&received_data[i+3]=='4')
            {
                start_rx = true;
                is_parsing = true;
                i++; // Skip the next '6'
            }
            else if (i < received_data.size() - 1 && received_data[i] == 'A' && received_data[i + 1] == 'A')
            {
                start_rx = false;
                if (is_parsing)
                {
                    // 解析并处理数据
                    recv_callback_udp(parsed_data);
                    std::cout<<"解析的数据:"<<parsed_data<<std::endl;
                    parsed_data.clear();
                    is_parsing = false;
                }
                i++; // Skip the next 'A'
            }
            else if (start_rx && is_parsing)
            {
                // 提取数据
                parsed_data += received_data[i];
            }
        }
    }
}

//----------------------------------------------------------------------------//
// Thread loop to move data from RX buffer to RAM as fast as possible
// so as to avoid buffer overflows if RX buffer is small.
void MavlinkUDP::bufferize()
{
    size_t length = 256;
    char buffer[length];
    while(true)
    {
        socklen_t fromlen = sizeof(struct sockaddr);
        // 接收广播消息 2023-11-20
        ssize_t nb_read = recvfrom(sock, (void *)buffer, length, 0, NULL, NULL); //
        if(nb_read == -1)
            throw std::logic_error("Unable to read from UDP socket.");
        std::cout<<"Received broadcast message"<<buffer<<std::endl;
        buffer[nb_read]='\0';
        std::string receivedData(buffer,nb_read);
        std::cout<<receivedData<<std::endl;
        
        // 判断是否为心跳帧

            std::string heartbeatFrame = "6604"+std::to_string(ID)+"00AA";
            if(receivedData==heartbeatFrame){
                std::string heartbeatResponse="6604"+std::to_string(ID)+"0000AA";
                send_string(heartbeatResponse);     
        }
        else{
            ssize_t nb_write = write(storage_pipe[1], buffer, nb_read);
            if(nb_write == -1 || nb_write < nb_read)
                throw std::logic_error("Unable to write to pipe."); //TODO figure out why the write fail instead of throwing error immediately
            }
    }
        
}
//----------------------------------------------------------------------------//
bool MavlinkUDP::send_message(mavlink_message_t &msg)
{
    uint8_t buf[512];
    ssize_t bytes_sent;
    uint16_t len;
    len = mavlink_msg_to_send_buffer(buf, &msg);

    mutex.lock();
    bytes_sent = sendto(sock, buf, len, 0, (struct sockaddr*)&gcAddr, sizeof(struct sockaddr_in));
    mutex.unlock();

    return len == bytes_sent;
}
bool MavlinkUDP::send_string(const std::string& msg)
{
    char buf[512];
    ssize_t bytes_sent = 0;
    uint16_t len = msg.size();
    strcpy(buf, msg.c_str());

    mutex.lock();
        bytes_sent = sendto(sock, buf, len, 0, (struct sockaddr*)&gcAddr, sizeof(struct sockaddr_in));
    mutex.unlock();

    return len == bytes_sent;
}
//----------------------------------------------------------------------------//
