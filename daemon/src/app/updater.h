// Software update from the dashboard, and the network address of the device. Both only do
// something on a coprocessor where Orion runs as a systemd service (docs/IMAGE.md).
#pragma once

#include <mutex>
#include <optional>
#include <string>

#include "config/types.h"

namespace orion {

/// ELF e_machine of an executable (183 = AArch64, 62 = x86-64), 0 if it is not a 64-bit ELF file.
int elf_machine(const std::string& path);

class Updater {
 public:
  explicit Updater(std::string data_dir);

  /// Checks a release archive (orion-vision-<version>-linux-arm64.tar.gz) and starts installing it
  /// in a separate systemd unit, because the installation stops oriond. The unit goes back to the
  /// previous version when the new one does not come up. False + `err` + HTTP status when the
  /// archive is refused; nothing has changed then.
  bool start(const std::string& archive, std::string& err, int& http_status);
  /// docs/API.md UpdateStatus.
  json status();
  /// Forgets the result of the last update (not while one is running).
  void dismiss();
  /// One line when the last update failed, until dismiss() or the next one, else "".
  std::string warning();

  /// docs/API.md NetworkAddress.
  json address();
  /// "dhcp" or a static 10.TE.AM.<host>. Takes effect about a second later, after the response.
  bool set_address(const std::string& mode, std::optional<int> team, int host, std::string& err, int& http_status);

 private:
  std::string unsupported() const;   // "" = updates work here
  std::string dir_;                  // <data>/updates
  std::mutex mu_;
};

}  // namespace orion
