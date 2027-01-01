#include "phone_send.hpp"

#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>

#include <algorithm>
#include <random>

namespace z1app {

namespace {
std::vector<std::pair<std::string, bool>> local_ipv4() {  // (address, has a default gateway)
    std::vector<std::pair<std::string, bool>> out;
    ULONG len = 16 * 1024;
    std::vector<unsigned char> buf(len);
    auto* aa = (IP_ADAPTER_ADDRESSES*)buf.data();
    if (GetAdaptersAddresses(AF_INET, GAA_FLAG_INCLUDE_GATEWAYS, nullptr, aa, &len) == ERROR_BUFFER_OVERFLOW) {
        buf.resize(len);
        aa = (IP_ADAPTER_ADDRESSES*)buf.data();
    }
    if (GetAdaptersAddresses(AF_INET, GAA_FLAG_INCLUDE_GATEWAYS, nullptr, aa, &len) != NO_ERROR) return out;
    for (auto* a = aa; a; a = a->Next) {
        if (a->OperStatus != IfOperStatusUp || a->IfType == IF_TYPE_SOFTWARE_LOOPBACK) continue;
        for (auto* u = a->FirstUnicastAddress; u; u = u->Next) {
            char s[64] = {0};
            auto* sin = (sockaddr_in*)u->Address.lpSockaddr;
            inet_ntop(AF_INET, &sin->sin_addr, s, sizeof s);
            if (std::string(s).rfind("169.254.", 0) == 0) continue;  // link-local
            out.push_back({s, a->FirstGatewayAddress != nullptr});
        }
    }
    std::stable_sort(out.begin(), out.end(), [](auto& x, auto& y) { return x.second > y.second; });
    return out;
}
}  // namespace

bool FileServer::start(const std::string& filename, const std::string& content, std::string& err) {
    stop();
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) { err = "network start failed"; return false; }
    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) { err = "cannot open a socket"; return false; }
    int port = 0;
    for (int p = 8765; p < 8785 && !port; ++p) {
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port = htons((u_short)p);
        if (bind(s, (sockaddr*)&a, sizeof a) == 0) port = p;
    }
    if (!port || listen(s, 4) != 0) { closesocket(s); err = "no free port between 8765 and 8784"; return false; }
    std::random_device rd;
    const char* al = "abcdefghjkmnpqrstuvwxyz23456789";
    m_token.clear();
    for (int i = 0; i < 8; ++i) m_token += al[rd() % 31];
    m_name = filename;
    m_body = content;
    m_urls.clear();
    for (auto& ip : local_ipv4()) m_urls.push_back("http://" + ip.first + ":" + std::to_string(port) + "/" + m_token + "/" + m_name);
    if (m_urls.empty()) { closesocket(s); err = "this PC has no network address (is it on the home network?)"; return false; }
    m_sock = (unsigned long long)s;
    m_downloads = 0;
    m_stop = false;
    m_running = true;
    m_thread = std::thread([this]() { loop(); });
    return true;
}

void FileServer::stop() {
    m_stop = true;
    if (m_thread.joinable()) m_thread.join();
    if (m_sock != ~0ull) { closesocket((SOCKET)m_sock); m_sock = ~0ull; }
    m_running = false;
}

void FileServer::loop() {
    SOCKET ls = (SOCKET)m_sock;
    const std::string file_path = "/" + m_token + "/" + m_name;
    while (!m_stop) {
        fd_set rd;
        FD_ZERO(&rd);
        FD_SET(ls, &rd);
        timeval tv{0, 200000};
        if (select(0, &rd, nullptr, nullptr, &tv) <= 0) continue;
        SOCKET c = accept(ls, nullptr, nullptr);
        if (c == INVALID_SOCKET) continue;
        DWORD to = 3000;
        setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, (const char*)&to, sizeof to);
        std::string req;
        char buf[2048];
        while (req.find("\r\n\r\n") == std::string::npos && req.size() < 16384) {
            int n = recv(c, buf, sizeof buf, 0);
            if (n <= 0) break;
            req.append(buf, n);
        }
        std::string method, path;
        {
            size_t a = req.find(' '), b = a == std::string::npos ? a : req.find(' ', a + 1);
            if (b != std::string::npos) { method = req.substr(0, a); path = req.substr(a + 1, b - a - 1); }
        }
        std::string head, body;
        if ((method == "GET" || method == "HEAD") && path == file_path) {
            head = "HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\nContent-Disposition: attachment; filename=\"" + m_name +
                   "\"\r\nContent-Length: " + std::to_string(m_body.size()) + "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
            if (method == "GET") { body = m_body; ++m_downloads; }
        } else if (method == "GET" && (path == "/" + m_token || path == "/" + m_token + "/")) {
            body = "<!doctype html><meta name=viewport content='width=device-width'><title>Burin</title><body style='font:18px sans-serif;padding:24px'>"
                   "<p>G-code from Burin:</p><p><a href='" + file_path + "' download>" + m_name + "</a></p>"
                   "<p>After downloading, switch to the Z1's Wi-Fi and upload it in Makera's app.</p></body>";
            head = "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n";
        } else {
            body = "not found";
            head = "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nContent-Length: 9\r\nConnection: close\r\n\r\n";
        }
        std::string out = head + body;
        size_t sent = 0;
        while (sent < out.size()) {
            int n = send(c, out.data() + sent, (int)std::min<size_t>(out.size() - sent, 1 << 16), 0);
            if (n <= 0) break;
            sent += n;
        }
        shutdown(c, SD_SEND);
        closesocket(c);
    }
}

}  // namespace z1app
