#pragma once
#include <string>
#include <vector>

#include "lio_sam_offline/audit.hpp"

namespace lio_sam_offline {

// Signing and sealing files of any kind the way that Florida allows in Rule 5J-17.062(4), F.A.C.: a "signature" file lists them
// with their SHA-256, and a page with the SHA-256 of the signature file is printed, and signed, dated and sealed by hand.
// Nothing here is a signature by itself.

struct Signer {
  std::string name, psm;    // the license number as a professional surveyor and mapper
  std::string description;  // of the documents, brief
  std::string business;     // name, certificate of authorization number, address; may be empty
};

struct Sealed {
  AuditFile signature;           // the signature file
  std::string page;              // path of the page to print
  std::vector<AuditFile> files;  // that it lists
};
// Writes the signature file to `path`, and the page beside it: NAME-to-sign.html. The files are named without their folders, so
// no two may have the same name. `map` and the fingerprint of `trail` go into the signature file if there are any.
// Throws std::runtime_error, before writing anything, if something is missing or a file cannot be read.
Sealed sealFiles(const Signer& signer, const std::vector<std::string>& files, const std::string& path,
                 const std::string& map = {}, const AuditTrail& trail = {});

struct SealCheck {
  std::string sha256;  // of the signature file: to be compared with the signed page
  std::string name, psm, description;
  std::vector<std::string> files;     // that are listed
  std::vector<std::string> problems;  // one sentence each. Empty: every listed file is as it was
};
// The files must be in the folder of the signature file. `expected` is the SHA-256 on the signed page, if known; spaces in it do
// not matter. Throws std::runtime_error if `path` is not a signature file.
SealCheck checkSeal(const std::string& path, const std::string& expected = {});

// Which of these the trail knows as an export that was different. One sentence each.
std::vector<std::string> notAsExported(const AuditTrail& trail, const std::vector<AuditFile>& files);

}  // namespace lio_sam_offline
