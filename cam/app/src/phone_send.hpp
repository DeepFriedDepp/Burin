// "Send to phone": serve one G-code file on the home network for a short time, so the phone can
// download it (by scanning a QR code) before switching to the Z1's own Wi-Fi. Nothing here talks
// to the machine.
#pragma once
#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace z1app {

class FileServer {
public:
    ~FileServer() { stop(); }
    // Serves `content` as `filename` under a random path; picks a free port from 8765 up.
    bool start(const std::string& filename, const std::string& content, std::string& err);
    void stop();
    bool running() const { return m_running.load(); }
    std::vector<std::string> urls() const { return m_urls; }  // one per IPv4 address of this PC (gateway first)
    int downloads() const { return m_downloads.load(); }
    double started_at = 0;  // glfwGetTime() when started (for the auto-stop)

private:
    void loop();
    std::atomic<bool> m_running{false}, m_stop{false};
    std::atomic<int> m_downloads{0};
    std::thread m_thread;
    unsigned long long m_sock = ~0ull;
    std::string m_name, m_body, m_token;
    std::vector<std::string> m_urls;
};

}  // namespace z1app
