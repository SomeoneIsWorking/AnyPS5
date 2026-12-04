#include "prx/libScePad/include/PadControl.hpp"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace Pad {
namespace {
constexpr auto kHangupCheck = std::chrono::milliseconds(100);

bool HungUp(int client) {
    pollfd check{client, POLLRDHUP, 0};
    return poll(&check, 1, 0) > 0 && (check.revents & (POLLRDHUP | POLLHUP | POLLERR)) != 0;
}

void Send(int client, const std::string& text) {
    // A client gone mid-reply is the same as one that hung up: nothing to do.
    (void)send(client, text.data(), text.size(), MSG_NOSIGNAL);
}
}

PadControl::PadControl(std::filesystem::path socketPath) : path(std::move(socketPath)) {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    const auto text = path.string();
    if (text.size() >= sizeof(address.sun_path)) throw std::invalid_argument("PadControl: socket path too long: " + text);
    std::memcpy(address.sun_path, text.c_str(), text.size() + 1);
    std::filesystem::remove(path);
    listener = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (listener < 0) throw std::runtime_error("PadControl: socket: " + std::string(std::strerror(errno)));
    if (bind(listener, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0 || listen(listener, 1) != 0) {
        const std::string error = std::strerror(errno);
        close(listener);
        throw std::runtime_error("PadControl: " + text + ": " + error);
    }
    server = std::thread([this] { Serve(); });
    std::fprintf(stderr, "[pad] control socket %s\n", text.c_str());
}

PadControl::~PadControl() {
    {
        std::lock_guard lock(mutex);
        stopping = true;
    }
    changed.notify_all();
    shutdown(listener, SHUT_RDWR);
    close(listener);
    if (server.joinable()) server.join();
    std::filesystem::remove(path);
}

InputCommandFile::Input PadControl::OnRead() {
    std::lock_guard lock(mutex);
    ++reads;
    if (remaining == 0) return {};
    const auto applied = input;
    if (--remaining == 0) {
        input = {};
        finishedAt = reads;
        changed.notify_all();
    }
    return applied;
}

void PadControl::Serve() {
    while (true) {
        const int client = accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
        if (client < 0) {
            if (errno == EINTR) continue;
            return;
        }
        Answer(client);
        close(client);
        std::lock_guard lock(mutex);
        if (stopping) return;
    }
}

void PadControl::Answer(int client) {
    std::string pending;
    char buffer[256];
    while (true) {
        const auto got = recv(client, buffer, sizeof(buffer), 0);
        if (got <= 0) return;
        pending.append(buffer, static_cast<std::size_t>(got));
        for (auto end = pending.find('\n'); end != std::string::npos; end = pending.find('\n')) {
            const auto line = InputCommandFile::ParseLine(pending.substr(0, end));
            pending.erase(0, end + 1);
            if (!line) {
                Send(client, "error\n");
                continue;
            }
            std::unique_lock lock(mutex);
            input = line->input;
            remaining = line->count;
            while (remaining != 0 && !stopping) {
                changed.wait_for(lock, kHangupCheck);
                if (remaining != 0 && HungUp(client)) {
                    remaining = 0;
                    input = {};
                    return;
                }
            }
            if (stopping) return;
            const auto at = finishedAt;
            lock.unlock();
            Send(client, std::to_string(line->id) + " done read=" + std::to_string(at) + "\n");
        }
    }
}
}
