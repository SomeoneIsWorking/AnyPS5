#ifndef CORE_LIBS_PRX_LIBSCEPAD_PADCONTROL_HPP
#define CORE_LIBS_PRX_LIBSCEPAD_PADCONTROL_HPP

#include "prx/libScePad/include/InputCommandFile.hpp"

#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <thread>

namespace Pad {
// APS5_PAD_CONTROL=<socket path>: a control socket in the game process. Each request holds an input
// for an exact number of the guest's port-0 pad reads and is answered once they have happened, so a
// client drives on the game's own input clock. One client at a time; a client that hangs up cancels
// its request.
// Request: an InputCommandFile line, its count in reads (`<id> 0 <n>` waits n reads).
// Reply:   `<id> done read=<reads so far>`, or `error` for a line that does not parse.
class PadControl {
public:
    explicit PadControl(std::filesystem::path socketPath);
    ~PadControl();
    PadControl(const PadControl&) = delete;
    PadControl& operator=(const PadControl&) = delete;

    // One guest read of port 0: counts it and returns the input to apply.
    InputCommandFile::Input OnRead();

private:
    void Serve();
    void Answer(int client);

    std::filesystem::path path;
    int listener = -1;
    std::mutex mutex;
    std::condition_variable changed;
    std::uint64_t reads = 0;
    std::uint64_t remaining = 0;
    std::uint64_t finishedAt = 0;
    InputCommandFile::Input input;
    bool stopping = false;
    std::thread server;
};
}

#endif
