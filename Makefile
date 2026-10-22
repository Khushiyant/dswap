all install clean:
	$(MAKE) -C userspace $@

# Forward any other target to userspace.
Makefile: ;
%:
	$(MAKE) -C userspace $@

.PHONY: all install clean
