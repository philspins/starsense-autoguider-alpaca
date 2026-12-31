#include "celestron/serial.hpp"

#include <algorithm>
#include <cstdio>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <initguid.h>
#include <devguid.h>
#include <setupapi.h>
#else
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace celestron {

#ifdef _WIN32
namespace {

class SerialPort : public ByteStream {
public:
    SerialPort(const std::string& port, unsigned baud) : name_(port) {
        handle_ = ::CreateFileA(("\\\\.\\" + port).c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
        if (handle_ == INVALID_HANDLE_VALUE) {
            const DWORD e = ::GetLastError();
            if (e == ERROR_ACCESS_DENIED) throw LinkError(port + " is in use by another program, such as CPWI");
            if (e == ERROR_FILE_NOT_FOUND) throw LinkError("there is no port " + port);
            throw LinkError("cannot open " + port + " (Windows error " + std::to_string(e) + ")");
        }
        DCB d{};
        d.DCBlength = sizeof d;
        d.BaudRate = baud;
        d.fBinary = TRUE;
        d.ByteSize = 8;
        d.Parity = NOPARITY;
        d.StopBits = ONESTOPBIT;
        d.fDtrControl = DTR_CONTROL_ENABLE;
        d.fRtsControl = RTS_CONTROL_ENABLE;
        if (!::SetCommState(handle_, &d)) {
            const DWORD e = ::GetLastError();
            ::CloseHandle(handle_);
            throw LinkError("cannot set up " + port + " (Windows error " + std::to_string(e) + ")");
        }
    }
    ~SerialPort() override { ::CloseHandle(handle_); }

    void write(const Bytes& data) override {
        timeouts(1);
        DWORD n = 0;
        if (!::WriteFile(handle_, data.data(), static_cast<DWORD>(data.size()), &n, nullptr) || n != data.size()) fail("write to");
    }
    Bytes read(std::chrono::milliseconds timeout) override {
        timeouts(static_cast<DWORD>(std::max<long long>(timeout.count(), 1)));
        Bytes data(256);
        DWORD n = 0;
        if (!::ReadFile(handle_, data.data(), static_cast<DWORD>(data.size()), &n, nullptr)) fail("read from");
        data.resize(n);
        return data;
    }
    void discardInput() override {
        if (!::PurgeComm(handle_, PURGE_RXCLEAR)) fail("read from");
    }

private:
    // These values make a read return as soon as anything has arrived.
    void timeouts(DWORD read) {
        COMMTIMEOUTS t{MAXDWORD, MAXDWORD, read, 0, 2000};
        if (!::SetCommTimeouts(handle_, &t)) fail("use");
    }
    [[noreturn]] void fail(const char* what) const {
        throw LinkError(std::string("cannot ") + what + " " + name_ + " (Windows error " + std::to_string(::GetLastError()) + ")");
    }
    std::string name_;
    HANDLE handle_ = INVALID_HANDLE_VALUE;
};

} // namespace

std::unique_ptr<ByteStream> openSerial(const std::string& port, unsigned baud) { return std::make_unique<SerialPort>(port, baud); }

std::vector<std::string> findUsbSerial(std::uint16_t vendor, std::uint16_t product) {
    char wanted[32];
    std::snprintf(wanted, sizeof wanted, "USB\\VID_%04X&PID_%04X", vendor, product);
    std::vector<std::string> found;
    const HDEVINFO list = ::SetupDiGetClassDevsA(&GUID_DEVCLASS_PORTS, nullptr, nullptr, DIGCF_PRESENT);
    if (list == INVALID_HANDLE_VALUE) return found;
    SP_DEVINFO_DATA device{};
    device.cbSize = sizeof device;
    for (DWORD i = 0; ::SetupDiEnumDeviceInfo(list, i, &device); ++i) {
        char id[512] = {};
        if (!::SetupDiGetDeviceInstanceIdA(list, &device, id, sizeof id, nullptr)) continue;
        std::string s = id;
        for (auto& c : s)
            if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
        if (!s.starts_with(wanted)) continue;
        const HKEY key = ::SetupDiOpenDevRegKey(list, &device, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
        if (key == INVALID_HANDLE_VALUE) continue;
        char port[64] = {};
        DWORD size = sizeof port;
        if (::RegGetValueA(key, nullptr, "PortName", RRF_RT_REG_SZ, nullptr, port, &size) == ERROR_SUCCESS) found.emplace_back(port);
        ::RegCloseKey(key);
    }
    ::SetupDiDestroyDeviceInfoList(list);
    return found;
}

#else
namespace {

class SerialPort : public ByteStream {
public:
    SerialPort(const std::string& port, unsigned baud) : name_(port) {
        const speed_t speed = baud == 9600 ? B9600 : baud == 19200 ? B19200 : baud == 115200 ? B115200 : B0;
        if (speed == B0) throw LinkError("unsupported speed for " + port);
        fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) throw LinkError("cannot open " + port + ": " + std::strerror(errno));
        termios t{};
        if (::ioctl(fd_, TIOCEXCL) != 0 || ::tcgetattr(fd_, &t) != 0) closeAndFail();
        ::cfmakeraw(&t);
        t.c_cflag |= CLOCAL | CREAD;
        t.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | PARENB | CRTSCTS);
        ::cfsetispeed(&t, speed);
        ::cfsetospeed(&t, speed);
        if (::tcsetattr(fd_, TCSANOW, &t) != 0) closeAndFail();
    }
    ~SerialPort() override { ::close(fd_); }

    void write(const Bytes& data) override {
        for (std::size_t done = 0; done < data.size();) {
            wait(POLLOUT, 2000);
            const auto n = ::write(fd_, data.data() + done, data.size() - done);
            if (n <= 0) fail("write to");
            done += static_cast<std::size_t>(n);
        }
    }
    Bytes read(std::chrono::milliseconds timeout) override {
        if (!wait(POLLIN, static_cast<int>(std::max<long long>(timeout.count(), 1)))) return {};
        Bytes data(256);
        const auto n = ::read(fd_, data.data(), data.size());
        if (n <= 0) fail("read from"); // ready but empty: the device is gone
        data.resize(static_cast<std::size_t>(n));
        return data;
    }
    void discardInput() override { ::tcflush(fd_, TCIFLUSH); }

private:
    bool wait(short what, int ms) {
        pollfd p{fd_, what, 0};
        const int n = ::poll(&p, 1, ms);
        if (n < 0 && errno == EINTR) return false;
        if (n < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) fail("use");
        return n > 0;
    }
    [[noreturn]] void fail(const char* what) const { throw LinkError(std::string("cannot ") + what + " " + name_ + ": " + std::strerror(errno)); }
    [[noreturn]] void closeAndFail() {
        const std::string why = std::strerror(errno);
        ::close(fd_);
        throw LinkError("cannot set up " + name_ + ": " + why);
    }
    std::string name_;
    int fd_ = -1;
};

} // namespace

std::unique_ptr<ByteStream> openSerial(const std::string& port, unsigned baud) { return std::make_unique<SerialPort>(port, baud); }

std::vector<std::string> findUsbSerial(std::uint16_t vendor, std::uint16_t product) {
    namespace fs = std::filesystem;
    char v[8], p[8];
    std::snprintf(v, sizeof v, "%04x", vendor);
    std::snprintf(p, sizeof p, "%04x", product);
    std::vector<std::string> found;
    std::error_code e;
    for (const auto& tty : fs::directory_iterator("/sys/class/tty", e)) {
        auto dir = fs::canonical(tty.path() / "device", e);
        for (int up = 0; !e && up < 4 && dir.has_parent_path(); ++up, dir = dir.parent_path()) {
            std::string a, b;
            if (std::ifstream(dir / "idVendor") >> a && std::ifstream(dir / "idProduct") >> b) {
                if (a == v && b == p) found.push_back("/dev/" + tty.path().filename().string());
                break;
            }
        }
        e.clear();
    }
    return found;
}
#endif

} // namespace celestron
