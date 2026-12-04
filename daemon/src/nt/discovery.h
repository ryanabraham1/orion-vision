// Robot discovery: team number -> candidate NT server addresses (mirroring WPILib's
// NetworkTableInstance::SetServerTeam), NT server setting validation / normalisation, and a
// non-blocking, caching host name resolver (getaddrinfo can hang for seconds on mDNS / DNS).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace hyperion::discovery {

constexpr int kNtPort = 5810;

struct Target {
  std::string host;   // IP literal or host name (IPv6 literals without brackets)
  int port = kNtPort;
  bool operator==(const Target&) const = default;
  /// "host:port" ("[v6]:port" for IPv6 literals).
  std::string str() const;
};

/// 10.TE.AM.2 for team TEAM (1..25599); "" outside that range.
std::string team_to_address(int team);

/// Candidate NT servers for a team, in the order they are listed by WPILib:
/// first the 2026 (roboRIO) list, then the entries only the 2027 (SystemCore) list adds.
std::vector<Target> team_targets(int team, int port = kNtPort);

/// Strict dotted-quad IPv4 parser: exactly four decimal fields 0..255, each 1..3 digits. Leading
/// zeros are decimal ("10.02.054.2" -> "10.2.54.2"), never octal (inet_aton would read "010" as 8).
/// Returns the normalised address, or nullopt if `s` is not a dotted quad.
std::optional<std::string> parse_ipv4(std::string_view s);

/// Parses an NT server setting: "host", "host:port", "a.b.c.d[:port]", "[v6]" or "[v6]:port".
/// Host names must be valid DNS names (labels of [A-Za-z0-9-_], 1..63 chars, not starting or
/// ending with '-', total <= 253). Anything made only of digits and dots must be a valid IPv4
/// address. On success returns the target with the IPv4 address normalised; otherwise nullopt
/// with `err` set to a message suitable for a 400 response.
std::optional<Target> parse_server(std::string_view s, std::string& err);

/// Canonical text of a parsed server setting (port omitted when it is the default).
std::string format_server(const Target& t);

bool is_ip_literal(const std::string& host);

/// One planned TCP connect of a discovery round.
struct PlannedAttempt {
  size_t cand;        // index into the target list
  std::string addr;   // numeric address
  int port;
};

/// The connects of one reconnect round: every address of every resolved candidate, all tried at
/// once. Candidates still penalised (their WebSocket upgrade failed recently, i.e. something
/// other than an NT server answers there) are left out while any other resolved candidate is
/// available, so a wrong server cannot starve the real one. `addrs[i]` empty = not resolved.
std::vector<PlannedAttempt> plan_round(const std::vector<Target>& targets,
                                       const std::vector<std::vector<std::string>>& addrs,
                                       const std::vector<int64_t>& penalty_until_us, int64_t now_us);

/// Non-blocking resolver with a cache. Each host is resolved on its own detached worker thread,
/// so a hung getaddrinfo never blocks a caller, the session loop or shutdown. Successful results
/// are cached for 30 s and failures for 3 s; a stale success keeps being returned while it is
/// refreshed in the background.
class Resolver {
 public:
  struct Result {
    enum State { Pending, Ok, Failed } state = Pending;
    std::vector<std::string> addrs;   // numeric addresses, IPv4 first
    std::string error;
  };
  /// Waits at most `wait_ms` (0 = never waits). IP literals are answered immediately.
  Result lookup(const std::string& host, int wait_ms = 0);

  /// Test hook (fault injection / unit tests): consulted instead of getaddrinfo. Return
  /// nullopt to fall through to the system resolver. May block (simulates a hung lookup).
  using Override = std::function<std::optional<Result>(const std::string& host)>;
  void set_override(Override o);
  void clear_cache();

  static Resolver& instance();
  Resolver();

 private:
  struct State;
  std::shared_ptr<State> st_;
};

}  // namespace hyperion::discovery
