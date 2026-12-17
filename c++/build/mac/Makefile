##################################################
# PROJECT: DynamixelSDK - ROBOTIS CO., Ltd.
##################################################

#---------------------------------------------------------------------
# C++ COMPILER, COMPILER FLAGS, AND TARGET PROGRAM NAME
#---------------------------------------------------------------------
DIR_DXL     = ../..
DIR_OBJS    = ./.objects/$(MAJ_VERSION)

INSTALL_ROOT = /usr/local

MAJ_VERSION = 3
MIN_VERSION = 0
REV_VERSION = 0

TARGET      = libdxl_mac_cpp.dylib
TARGET1     = $(basename $(TARGET)).$(MAJ_VERSION).dylib
TARGET2     = $(basename $(TARGET)).$(MAJ_VERSION).$(MIN_VERSION).dylib
TARGET3     = $(basename $(TARGET)).$(MAJ_VERSION).$(MIN_VERSION).$(REV_VERSION).dylib

CHK_DIR_EXISTS = test -d
PRINT       = echo
STRIP       = strip
AR          = ar
ARFLAGS     = cr
LD          = g++
LDFLAGS     = -dynamiclib -fPIC -Wl,-install_name,$(INSTALL_ROOT)/lib/$(TARGET1)
CP_ALL      = cp -r
RM          = rm
RM_ALL      = rm -rf
MKDIR       = mkdir
CC          = gcc
CX          = g++
CCFLAGS     = -O2 -O3 -D_GNU_SOURCE -Wall -c $(INCLUDES) -fPIC -g
CXFLAGS     = -std=c++17 -O2 -O3 -D_GNU_SOURCE -Wall -c $(INCLUDES) -fPIC -g
INCLUDES    += -I$(DIR_DXL)/include/dynamixel_sdk

#---------------------------------------------------------------------
# SDK Files
#---------------------------------------------------------------------
SOURCES  = src/dynamixel_sdk/group_bulk_read.cpp \
           src/dynamixel_sdk/group_bulk_write.cpp \
           src/dynamixel_sdk/group_sync_read.cpp \
           src/dynamixel_sdk/group_sync_write.cpp \
           src/dynamixel_sdk/group_fast_bulk_read.cpp \
           src/dynamixel_sdk/group_fast_sync_read.cpp \
           src/dynamixel_sdk/group_opt_sync_read.cpp \
           src/dynamixel_sdk/group_handler.cpp \
           src/dynamixel_sdk/packet_handler.cpp \
           src/dynamixel_sdk/port_handler.cpp \
           src/dynamixel_sdk/port_handler_dynamixel_hub.cpp \
           src/dynamixel_sdk/protocol1_packet_handler.cpp \
           src/dynamixel_sdk/protocol2_packet_handler.cpp \
           src/dynamixel_sdk/port_handler_mac.cpp \


OBJECTS=$(addsuffix .o,$(addprefix $(DIR_OBJS)/,$(basename $(notdir $(SOURCES)))))


#---------------------------------------------------------------------
# COMPILING RULES
#---------------------------------------------------------------------
include ../shared_library.mk

install: install-library
    # copy the headers into the include directory
	@$(CHK_DIR_EXISTS) $(INSTALL_ROOT)/include/dynamixel_sdk || $(MKDIR) $(INSTALL_ROOT)/include/dynamixel_sdk
	$(CP_ALL) $(DIR_DXL)/include/dynamixel_sdk/* $(INSTALL_ROOT)/include/dynamixel_sdk

	$(LD_CONFIG)

uninstall: check-abi
	$(RM) $(INSTALL_ROOT)/lib/$(TARGET)
	$(RM) $(INSTALL_ROOT)/lib/$(TARGET1)
	$(RM) $(INSTALL_ROOT)/lib/$(TARGET2)
	$(RM) $(INSTALL_ROOT)/lib/$(TARGET3)

	$(RM) $(INSTALL_ROOT)/include/dynamixel_sdk/dynamixel_sdk.h
	$(RM_ALL) $(INSTALL_ROOT)/include/dynamixel_sdk/*

reinstall: install


#---------------------------------------------------------------------
# Make rules for all .c and .cpp files in each directory
#---------------------------------------------------------------------

$(DIR_OBJS)/%.o: $(DIR_DXL)/src/dynamixel_sdk/%.c
	$(CC) $(CCFLAGS) -c $? -o $@

$(DIR_OBJS)/%.o: $(DIR_DXL)/src/dynamixel_sdk/%.cpp
	$(CX) $(CXFLAGS) -c $? -o $@

$(DIR_OBJS)/%.o: $(DIR_DXL)/src/dynamixel_sdk/%.c
	$(CC) $(CCFLAGS) -c $? -o $@

$(DIR_OBJS)/%.o: $(DIR_DXL)/src/dynamixel_sdk/%.cpp
	$(CX) $(CXFLAGS) -c $? -o $@

#---------------------------------------------------------------------
# END OF MAKEFILE
#---------------------------------------------------------------------
