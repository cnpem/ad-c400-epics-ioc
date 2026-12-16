# SPDX-FileCopyrightText: 2003 Argonne National Laboratory
#
# SPDX-License-Identifier: EPICS

TOP=../..

include $(TOP)/configure/CONFIG
#----------------------------------------
#  ADD MACRO DEFINITIONS AFTER THIS LINE
#=============================

#=============================
# Build the IOC application

PROD_IOC = c400
# c400.dbd will be created and installed
DBD += c400.dbd

# c400.dbd will be made up from these files:
c400_DBD += base.dbd

# Include dbd files from all support applications:
#c400_DBD += xxx.dbd
c400_DBD += c400.dbd

# Add all the support libraries needed by this IOC
#c400_LIBS += xxx
c400_LIBS += c400

# c400_registerRecordDeviceDriver.cpp derives from c400.dbd
c400_SRCS += c400_registerRecordDeviceDriver.cpp

# Build the main IOC entry point on workstation OSs.
c400_SRCS_DEFAULT += c400Main.cpp
c400_SRCS_vxWorks += -nil-

# Add support from base/src/vxWorks if needed
#c400_OBJS_vxWorks += $(EPICS_BASE_BIN)/vxComLibrary

# Finally link to the EPICS Base libraries
c400_LIBS += $(EPICS_BASE_IOC_LIBS)

PROD_NAME = $(PROD_IOC)
include $(ADCORE)/ADApp/commonDriverMakefile

#===========================

include $(TOP)/configure/RULES
#----------------------------------------
#  ADD RULES AFTER THIS LINE
