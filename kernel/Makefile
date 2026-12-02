# SPDX-License-Identifier: GPL-2.0
KDIR ?= /lib/modules/$(shell uname -r)/build

# OFED=/usr/src/ofa_kernel/default: build dswap_rdma.ko against MLNX_OFED
# (compile and link against its symbols; load it only where that OFED is the
# running rdma stack). dswap.ko is the same either way.
ifneq ($(OFED),)
OFED_ARGS = OFED=$(OFED) KBUILD_EXTRA_SYMBOLS=$(OFED)/Module.symvers
endif

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) $(OFED_ARGS) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

.PHONY: all clean
