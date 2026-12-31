#include "compass_config/FmsConfig.hpp"
#include "compass_config/ConfigError.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <limits>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace compass_config {
namespace {

struct File {
    explicit File(int fd) : fd(fd) {}
    File(const File&) = delete;
    File& operator=(const File&) = delete;
    ~File() { if (fd >= 0) ::close(fd); }
    int fd;
};

[[noreturn]] void fail(const std::filesystem::path& path) {
    throw ConfigError(Error::Write, path.string(), "cannot replace configuration");
}

class PendingFile {
public:
    explicit PendingFile(const std::filesystem::path& directory)
        : name_((directory / ".compass-XXXXXX").string()), file_(::mkstemp(name_.data())) {
        if (file_.fd < 0) fail(directory);
    }

    ~PendingFile() { if (!name_.empty()) ::unlink(name_.c_str()); }

    void publish(const std::filesystem::path& path, std::string_view data, const struct stat& original) {
        while (!data.empty()) {
            const auto written = ::write(file_.fd, data.data(), data.size());
            if (written < 0 && errno == EINTR) continue;
            if (written <= 0) fail(path);
            data.remove_prefix(static_cast<std::size_t>(written));
        }
        if (::fchown(file_.fd, original.st_uid, original.st_gid) != 0 ||
            ::fchmod(file_.fd, original.st_mode & 0777) != 0 ||
            ::fsync(file_.fd) != 0) fail(path);
        const int result = ::close(file_.fd);
        file_.fd = -1;
        if (result != 0 || ::rename(name_.c_str(), path.c_str()) != 0) fail(path);
        name_.clear();
    }

private:
    std::string name_;
    File file_;
};

} // namespace

std::uint64_t save_fms(const std::filesystem::path& path, const FmsConfig& config) {
    if (config.revision == std::numeric_limits<std::uint64_t>::max())
        throw ConfigError(Error::Conflict, "revision", "revision exhausted");
    auto next = config;
    ++next.revision;
    const auto data = serialize_fms(next);

    // Lock a stable inode across both the revision check and the atomic rename.
    const auto directory = path.has_parent_path() ? path.parent_path() : std::filesystem::path(".");
    File lock(::open(directory.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC));
    if (lock.fd < 0 || ::flock(lock.fd, LOCK_EX) != 0) fail(path);
    struct stat original{};
    if (::lstat(path.c_str(), &original) != 0 || !S_ISREG(original.st_mode)) fail(path);
    if (load_fms(path).revision != config.revision)
        throw ConfigError(Error::Conflict, "revision", "reload the current configuration");

    PendingFile file(directory);
    file.publish(path, data, original);
    if (::fsync(lock.fd) != 0)
        throw ConfigError(Error::Durability, path.string(), "file replaced, directory sync failed, reload before retry");
    return next.revision;
}

} // namespace compass_config
