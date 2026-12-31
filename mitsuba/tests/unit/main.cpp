// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// The unit tests of the importer and of its readers, in one program.

#include "test_support.h"

int main() {
  // A crash must not lose the names of the tests before it.
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  return RUN_ALL_TESTS();
}
