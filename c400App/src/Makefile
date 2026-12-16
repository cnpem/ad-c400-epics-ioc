# SPDX-FileCopyrightText: 2003 Argonne National Laboratory
#
# SPDX-License-Identifier: EPICS

TOP=../..

include $(TOP)/configure/CONFIG
#----------------------------------------
#  ADD MACRO DEFINITIONS AFTER THIS LINE
#=============================

#==================================================
# build a support library

LIBRARY_IOC += c400

# xxxRecord.h will be created from xxxRecord.dbd
#DBDINC += xxxRecord
# install c400.dbd into <top>/dbd
DBD += c400.dbd

# specify all source files to be compiled and added to the library
#c400_SRCS += xxx
c400_SRCS += c400drv.cpp

c400_LIBS += $(EPICS_BASE_IOC_LIBS)

include $(ADCORE)/ADApp/commonLibraryMakefile

#===========================

include $(TOP)/configure/RULES
#----------------------------------------
#  ADD RULES AFTER THIS LINE
