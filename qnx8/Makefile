# QNX SDP 8.0 Cross-Compilation Makefile (qcc aarch64le / x86_64)
# Requires QNX SDP 8.0 environment (source qnxsdp-env.sh)

ARCH ?= aarch64le
QCC  := qcc -Vgcc_nto$(ARCH)
CFLAGS := -std=c11 -O2 -Wall -Wextra -Werror -I../include -D__QNX__
LDFLAGS := -lsecpol

all: steerguard_resmgr

steerguard_resmgr: ../src/steerguard_core.c ../src/qnx8/steerguard_resmgr.c
	$(QCC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

secpol: steerguard.secpol
	secpolcompile -i steerguard.secpol -o steerguard.secpol.bin

ifs: steerguard_resmgr secpol
	mkifs -v steerguard_$(ARCH).build steerguard_$(ARCH).ifs

clean:
	rm -f steerguard_resmgr steerguard.secpol.bin steerguard_$(ARCH).ifs
