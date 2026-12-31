#include "Fixtures.hpp"
#include "compass_config/ConfigError.hpp"
#include "compass_config/FmsConfig.hpp"
#include <catch2/catch_test_macros.hpp>
#include <barrier>
#include <future>
#include <limits>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace compass_config;

TEST_CASE("Draft stays byte-identical on load and upgrades only on explicit save") {
    const auto text = fixtures::draft();
    fixtures::File file(text);
    auto config = load_fms(file.path);
    CHECK(fixtures::read(file.path) == text);
    config.control.traffic.pbs_max_branches = 128;
    REQUIRE(save_fms(file.path, config) == 2);
    const auto current = fixtures::read(file.path);
    CHECK(current.contains("schema_version: 2"));
    CHECK(current.contains("assignment_time_limit_ms: 50"));
    CHECK_FALSE(current.contains("CLEAR_PATH"));
    CHECK(current.contains("clear_path: false"));
    const auto reloaded = load_fms(file.path);
    CHECK(reloaded.revision == 2);
    CHECK(reloaded.control.traffic.pbs_max_branches == 128);
}

TEST_CASE("A stale editor cannot overwrite another editor's revision") {
    fixtures::File file;
    auto first = load_fms(file.path);
    const auto stale = first;
    first.control.automation.auto_parking = true;
    REQUIRE(save_fms(file.path, first) == 2);
    const auto current = fixtures::read(file.path);
    try {
        (void)save_fms(file.path, stale);
        FAIL("stale revision accepted");
    } catch (const ConfigError& e) {
        CHECK(e.kind == Error::Conflict);
    }
    CHECK(fixtures::read(file.path) == current);
}

TEST_CASE("Two simultaneous writers commit exactly one revision") {
    fixtures::File file;
    const auto config = load_fms(file.path);
    std::barrier start(2);
    const auto writer = [&](unsigned branches) {
        auto changed = config;
        changed.control.traffic.pbs_max_branches = branches;
        start.arrive_and_wait();
        try {
            (void)save_fms(file.path, changed);
            return branches;
        } catch (const ConfigError& e) {
            if (e.kind != Error::Conflict) throw;
            return 0u;
        }
    };
    auto first = std::async(std::launch::async, writer, 128);
    auto second = std::async(std::launch::async, writer, 512);
    const auto result = first.get() + second.get();
    CHECK((result == 128 || result == 512));
    const auto current = load_fms(file.path);
    CHECK(current.revision == 2);
    CHECK(current.control.traffic.pbs_max_branches == result);
}

TEST_CASE("Atomic replacement preserves Unix permissions and leaves no scratch file") {
    fixtures::File file;
    const auto permissions = fs::perms::owner_read | fs::perms::owner_write | fs::perms::group_read;
    fs::permissions(file.path, permissions);
    std::ifstream previous(file.path);
    const auto config = load_fms(file.path);
    REQUIRE(save_fms(file.path, config) == 2);
    CHECK(fs::status(file.path).permissions() == permissions);
    CHECK(std::distance(fs::directory_iterator(file.directory), fs::directory_iterator{}) == 1);
    const std::string snapshot(std::istreambuf_iterator<char>(previous), {});
    CHECK(snapshot == fixtures::read(FMS_EXAMPLE));
}

TEST_CASE("Invalid edits leave the current bytes intact") {
    fixtures::File file;
    auto config = load_fms(file.path);
    config.control.traffic.base_extension_threshold_m = 20;
    CHECK_THROWS_AS(save_fms(file.path, config), ConfigError);
    CHECK(fixtures::read(file.path) == fixtures::read(FMS_EXAMPLE));
}

TEST_CASE("An inaccessible destination does not cause a fallback or a partial update") {
    fixtures::File file;
    const auto config = load_fms(file.path);
    if (::geteuid() != 0) {
        fs::permissions(file.directory, fs::perms::owner_read | fs::perms::owner_exec);
        CHECK_THROWS_AS(save_fms(file.path, config), ConfigError);
        fs::permissions(file.directory, fs::perms::owner_all);
    }
    const auto link = file.directory / "another.yaml";
    fs::create_symlink(file.path, link);
    CHECK_THROWS_AS(save_fms(link, config), ConfigError);
    CHECK(fs::is_symlink(link));
    CHECK(fixtures::read(file.path) == fixtures::read(FMS_EXAMPLE));
}

TEST_CASE("Absent and damaged configurations are never overwritten by an ordinary save") {
    fixtures::File file("revision: 1\n");
    const auto config = load_fms(FMS_EXAMPLE);
    CHECK_THROWS_AS(save_fms(file.path, config), ConfigError);
    CHECK(fixtures::read(file.path) == "revision: 1\n");
    fs::remove(file.path);
    CHECK_THROWS_AS(load_fms(file.path), ConfigError);
    CHECK_THROWS_AS(save_fms(file.path, config), ConfigError);
    CHECK_FALSE(fs::exists(file.path));
}

TEST_CASE("An exhausted revision does not wrap around") {
    fixtures::File file;
    auto config = load_fms(file.path);
    config.revision = std::numeric_limits<std::uint64_t>::max();
    CHECK_THROWS_AS(save_fms(file.path, config), ConfigError);
    CHECK(load_fms(file.path).revision == 1);
}
