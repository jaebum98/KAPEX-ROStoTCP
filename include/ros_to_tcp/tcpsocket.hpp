#pragma once

#include "basesocket.hpp"
#include <string>
#include <string.h>
#include <functional>
#include <thread>
#include <mutex>
#include <sys/ioctl.h>
#include <linux/sockios.h>

class TCPSocket : public BaseSocket
{
public:
    // Event Listeners:
    std::function<void(std::string)> onMessageReceived;
    std::function<void(const char*, int)> onRawMessageReceived;
    std::function<void(int)> onSocketClosed;

    explicit TCPSocket(FDR_ON_ERROR, int socketId = -1) : BaseSocket(onError, TCP, socketId){}

    ~TCPSocket() { Stop(); }

    void Stop()
    {
        if (receiver.joinable())
        {
            {
                std::lock_guard<std::mutex> lock(send_mutex);
                if (!isClosed) shutdown(sock, SHUT_RDWR);
            }
            receiver.join();
        }
        Close();
    }

    void Close() override
    {
        std::lock_guard<std::mutex> lock(send_mutex);
        BaseSocket::Close();
    }

    bool CanSendTelemetry()
    {
        std::lock_guard<std::mutex> lock(send_mutex);
        int queued = 0;
        return !isClosed && ioctl(sock, SIOCOUTQ, &queued) == 0 && queued < 32768;
    }

    int Send(const char *bytes, size_t length)
    {
        std::lock_guard<std::mutex> lock(send_mutex);
        if (isClosed) return -1;
        size_t offset = 0;
        while (offset < length)
        {
            const auto sent = send(sock, bytes + offset, length - offset, MSG_NOSIGNAL);
            if (sent < 0 && errno == EINTR) continue;
            if (sent <= 0)
            {
                shutdown(sock, SHUT_RDWR);
                return -1;
            }
            offset += sent;
        }
        return static_cast<int>(offset);
    }

    int Send(std::string message) { return Send(message.data(), message.size()); }

    int SendJson(const std::string &json)
    {
        // json-over-tcp uses a two-byte signature and a four-byte LE payload size.
        std::string packet(6, '\0');
        packet[0] = static_cast<char>(206);
        const auto size = static_cast<uint32_t>(json.size());
        for (unsigned i = 0; i < 4; ++i) packet[i + 2] = static_cast<char>(size >> (8 * i));
        packet += json;
        return Send(packet.data(), packet.size());
    }

    void Connect(std::string host, uint16_t port, std::function<void()> onConnected = [](){}, FDR_ON_ERROR)
    {
        struct addrinfo hints, *res, *it;
        memset(&hints, 0, sizeof(hints));
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;

        // Get address info from DNS
        int status;
        if ((status = getaddrinfo(host.c_str(), NULL, &hints, &res)) != 0) {
            onError(errno, "Invalid address." + std::string(gai_strerror(status)));
            return;
        }

        for(it = res; it != NULL; it = it->ai_next)
        {
            if (it->ai_family == AF_INET) { // IPv4
                memcpy((void*)(&this->address), (void*)it->ai_addr, sizeof(sockaddr_in));
                break; // for now, just get first ip (ipv4).
            }
        }

        freeaddrinfo(res);

        this->Connect((uint32_t)this->address.sin_addr.s_addr, port, onConnected, onError);
    }
    void Connect(uint32_t ipv4, uint16_t port, std::function<void()> onConnected = [](){}, FDR_ON_ERROR)
    {
        if (receiver.joinable()) receiver.join();
        if (isClosed || sock < 0)
        {
            sock = socket(AF_INET, SOCK_STREAM, 0);
            isClosed = sock < 0;
            if (isClosed)
            {
                onError(errno, "Socket creation failed.");
                return;
            }
        }
        this->address.sin_family = AF_INET;
        this->address.sin_port = htons(port);
        this->address.sin_addr.s_addr = ipv4;

        this->setTimeout(5);

        // Try to connect.
        if (connect(this->sock, (const sockaddr *)&this->address, sizeof(sockaddr_in)) < 0)
        {
            onError(errno, "Connection failed to the host.");
            Close();
            return;
        }

        this->setTimeout(0);
        const timeval send_timeout{0, 150000};
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout));

        // Connected to the server, fire the event.
        onConnected();

        // Start listening from server:
        receiver = std::thread(Receive, this, false);
    }

    void Listen()
    {
        std::thread t(TCPSocket::Receive, this, true);
        t.detach();
    }

    void setAddressStruct(sockaddr_in addr) {this->address = addr;}
    sockaddr_in getAddressStruct() const {return this->address;}

private:
    std::mutex send_mutex;
    std::thread receiver;

    static void Receive(TCPSocket *socket, bool delete_when_closed)
    {
        char tempBuffer[socket->BUFFER_SIZE];
        int messageLength;

        while ((messageLength = recv(socket->sock, tempBuffer, socket->BUFFER_SIZE, 0)) > 0)
        {
            if(socket->onMessageReceived)
                socket->onMessageReceived(std::string(tempBuffer, messageLength));
            
            if(socket->onRawMessageReceived)
                socket->onRawMessageReceived(tempBuffer, messageLength);
        }

        socket->Close();
        if(socket->onSocketClosed)
            socket->onSocketClosed(errno);
        
        if (delete_when_closed)
            delete socket;
    }

    void setTimeout(int seconds)
    {
        struct timeval tv;      
        tv.tv_sec = seconds;
        tv.tv_usec = 0;

        setsockopt(this->sock, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof(tv));
        setsockopt(this->sock, SOL_SOCKET, SO_SNDTIMEO, (char *)&tv, sizeof(tv));
    }
};
