#include "core/privacy.h"

#include <atomic>

namespace privacy {

static std::atomic<bool> s_paired{false};
static std::atomic<int> s_plainRemote{0};

void setPaired(bool paired) { s_paired = paired; }
bool active() { return s_paired; }
bool redactOutput() { return s_paired && s_plainRemote > 0; }

PlainRemoteScope::PlainRemoteScope() { s_plainRemote++; }
PlainRemoteScope::~PlainRemoteScope() { s_plainRemote--; }

}  // namespace privacy
