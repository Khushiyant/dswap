DIS    ?= /opt/DIS
PREFIX ?= /usr/local
CFLAGS ?= -O2 -g
ASAN    = -O1 -fsanitize=address,undefined -fno-omit-frame-pointer
TSAN    = -O1 -fsanitize=thread -fno-omit-frame-pointer

# SISCI=0 builds uswap and libuswap.so without the ntb transport.
SISCI  ?= 1
ifeq ($(SISCI),1)
TOOLS   = pagebench uswap mcastbench mcastprobe ntbprobe
FABRIC  = fabric.c fabric.h ntbid.h
ALL_CFLAGS  = $(CPPFLAGS) $(CFLAGS) -Wall -Wextra -pthread -I$(DIS)/include -I$(DIS)/include/dis
ALL_LDFLAGS = $(LDFLAGS) -L$(DIS)/lib64 -Wl,-rpath,$(DIS)/lib64
LDLIBS     += -lsisci
else
TOOLS   = uswap
ALL_CFLAGS  = $(CPPFLAGS) $(CFLAGS) -Wall -Wextra -pthread -DNO_SISCI
ALL_LDFLAGS = $(LDFLAGS)
endif
LDLIBS     += -ldl

# RDMA=0 builds without the rdma transport; by default it is built when
# libibverbs and librdmacm are installed.
RDMA   ?= $(shell printf '\043include <infiniband/verbs.h>\n\043include <rdma/rdma_cma.h>\n' | $(CC) $(CPPFLAGS) -E -x c - >/dev/null 2>&1 && echo 1 || echo 0)
ifeq ($(RDMA),1)
RDMASRC  = rdma.c
ALL_CFLAGS += -DHAVE_RDMA
LDLIBS     += -libverbs -lrdmacm
endif
SRC     = $(filter %.c,$(FABRIC)) tcp.c util.c file.c backup.c $(RDMASRC)

all: $(TOOLS) uffdbench libuswap.so

pagebench pagebench-asan: ALL_CFLAGS += -mavx2

uswap uswap-asan: EXTRA = swap.c pin.c prom.c
uswap uswap-asan: swap.c pin.c prom.c swap.h emul.h

$(TOOLS): %: %.c $(FABRIC) tcp.c util.c file.c backup.c $(RDMASRC) transport.h
	$(CC) $(ALL_CFLAGS) $(ALL_LDFLAGS) $*.c $(EXTRA) $(SRC) $(LDLIBS) -o $@

# uffdbench uses neither SISCI nor the fabric, so it builds the same way
# with SISCI=1 and SISCI=0. It has no -asan build: sanitizer timings must
# never be cited.
uffdbench: uffdbench.c tcp.c util.c file.c transport.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -Wall -Wextra -pthread -DNO_SISCI $(LDFLAGS) uffdbench.c tcp.c util.c file.c -o $@

# Sanitizer builds, for correctness checks only.
$(TOOLS:=-asan): %-asan: %.c $(FABRIC) tcp.c util.c file.c backup.c $(RDMASRC) transport.h
	$(CC) $(ALL_CFLAGS) $(ASAN) $(ALL_LDFLAGS) $*.c $(EXTRA) $(SRC) $(LDLIBS) -o $@

# Hidden visibility keeps swap.c's globals from interposing on the program's;
# initial-exec TLS keeps __thread accesses in the SIGBUS handler from malloc.
libuswap.so: preload.c swap.c pin.c prom.c swap.h emul.h $(FABRIC) tcp.c util.c file.c backup.c $(RDMASRC) transport.h
	$(CC) $(ALL_CFLAGS) -fPIC -shared -fvisibility=hidden -ftls-model=initial-exec $(ALL_LDFLAGS) preload.c swap.c pin.c prom.c $(SRC) $(LDLIBS) -o $@

# ThreadSanitizer build of uswap, for check-tsan.
uswap-tsan: uswap.c swap.c pin.c prom.c swap.h emul.h $(FABRIC) tcp.c util.c file.c backup.c $(RDMASRC) transport.h
	$(CC) $(ALL_CFLAGS) $(TSAN) $(ALL_LDFLAGS) uswap.c swap.c pin.c prom.c $(SRC) $(LDLIBS) -o $@

apps: apps.c
	$(CC) $(CPPFLAGS) $(CFLAGS) -Wall -Wextra -pthread $(LDFLAGS) $< -lm -o $@

plugins/xor.so plugins/tee.so: %.so: %.c plugin.h swap.h transport.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -Wall -Wextra -shared -fPIC $< -o $@

# The decoder tests need an x86-64 Linux host, not SISCI.
test_emul: test_emul.c emul.h
	$(CC) -O1 -g -Wall -Wextra test_emul.c -o $@

test-emul: test_emul
	./test_emul

# Pure functions of ntbid.h; needs neither SISCI nor Linux.
test_ntbid: test_ntbid.c ntbid.h
	$(CC) -O1 -g -Wall -Wextra test_ntbid.c -o $@

test-ntbid: test_ntbid
	./test_ntbid

# Pure functions of ring.h, run with threads over plain memory; needs neither
# SISCI nor Linux, only x86 (the sfence, the crc32c instruction).
test_ring: test_ring.c ring.h transport.h
	$(CC) -O1 -g -Wall -Wextra -pthread test_ring.c -o $@

test_ring-tsan: test_ring.c ring.h transport.h
	$(CC) $(TSAN) -g -Wall -Wextra -pthread test_ring.c -o $@

test-ring: test_ring
	./test_ring

# setarch -R: see check-tsan.
test-ring-tsan: test_ring-tsan
	setarch $(shell uname -m) -R ./test_ring-tsan

# backup.c against a fake transport; its backup file goes in this directory.
test_backup: test_backup.c backup.c file.c transport.h
	$(CC) -O1 -g -Wall -Wextra -pthread test_backup.c backup.c file.c -o $@

test-backup: test_backup
	./test_backup

# One Linux machine, no fabric: tcp transport over loopback.
check: uswap libuswap.so apps plugins/xor.so plugins/tee.so test-ring test-backup
	RDMA=$(RDMA) ./check.sh

# The same checks under ThreadSanitizer; the libuswap steps run uninstrumented.
# setarch -R: TSan aborts on "unexpected memory mapping" with ASLR on.
check-tsan: uswap-tsan uswap libuswap.so apps plugins/xor.so plugins/tee.so test-ring-tsan test-backup
	RDMA=$(RDMA) USWAP=./uswap-tsan setarch $(shell uname -m) -R ./check.sh

install: $(TOOLS) uffdbench libuswap.so
	install -d $(DESTDIR)$(PREFIX)/bin
	install -m 755 $(TOOLS) uffdbench $(DESTDIR)$(PREFIX)/bin
	install -d $(DESTDIR)$(PREFIX)/lib
	install -m 755 libuswap.so $(DESTDIR)$(PREFIX)/lib
	install -d $(DESTDIR)$(PREFIX)/include/dswap
	install -m 644 plugin.h swap.h transport.h $(DESTDIR)$(PREFIX)/include/dswap
	install -d $(DESTDIR)$(PREFIX)/lib/systemd/system
	sed 's|@PREFIX@|$(PREFIX)|' uswap-donor@.service.in >uswap-donor@.service
	install -m 644 uswap-donor@.service $(DESTDIR)$(PREFIX)/lib/systemd/system

clean:
	rm -f $(TOOLS) uffdbench $(TOOLS:=-asan) uswap-tsan apps libuswap.so plugins/xor.so plugins/tee.so test_emul test_ntbid test_ring test_ring-tsan test_backup uswap-donor@.service

.PHONY: all install clean test-emul test-ntbid test-ring test-ring-tsan test-backup check check-tsan
