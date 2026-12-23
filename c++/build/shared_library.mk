################################################################################
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
################################################################################

$(TARGET): $(TARGET1)
	ln -sfn "$(TARGET1)" "$@"

$(TARGET1): $(TARGET3)
	ln -sfn "$(TARGET3)" "$@"

$(TARGET3): $(OBJECTS) Makefile ../shared_library.mk
	$(LD) $(LDFLAGS) -o "$@" $(OBJECTS) $(LIBRARIES)

$(OBJECTS): | makedirs

.PHONY: makedirs clean check-abi install-library install uninstall reinstall
makedirs:
	mkdir -p $(DIR_OBJS)/

clean:
	rm -f $(OBJECTS) $(TARGET) $(TARGET1) $(TARGET3)

# A legacy client can depend on the unversioned filename even if a .2 link exists.
check-abi:
	@lib="$(INSTALL_ROOT)/lib/$(TARGET)"; \
	if { test -e "$$lib" || test -L "$$lib"; } && \
	   test "$$(readlink "$$lib")" != "$(TARGET1)"; then \
	  echo "Incompatible library at $$lib. Use a separate INSTALL_ROOT or uninstall the old SDK and rebuild all C++ clients." >&2; \
	  exit 1; \
	fi; \
	for link in "$$lib".*; do \
	  if test -L "$$link" && test "$$(basename "$$(readlink "$$link")")" = "$(TARGET)"; then \
	    echo "Legacy link $$link depends on $$lib. Use a separate INSTALL_ROOT." >&2; \
	    exit 1; \
	  fi; \
	done

install-library: check-abi $(TARGET)
	mkdir -p "$(INSTALL_ROOT)/lib" "$(INSTALL_ROOT)/include"
	install -m 755 "$(TARGET3)" "$(INSTALL_ROOT)/lib/$(TARGET3)"
	ln -sfn "$(TARGET3)" "$(INSTALL_ROOT)/lib/$(TARGET2)"
	ln -sfn "$(TARGET3)" "$(INSTALL_ROOT)/lib/$(TARGET1)"
	ln -sfn "$(TARGET1)" "$(INSTALL_ROOT)/lib/$(TARGET)"
