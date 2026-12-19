# SPDX-License-Identifier: GPL-2.0
KERNELRELEASE ?= $(shell uname -r)

obj-m += tagtagtag-ears.o
dtbo-y += tagtagtag-ears.dtbo

targets += $(dtbo-y)

# Gracefully supporting the new always-y without cutting off older target with kernel 4.x
ifeq ($(firstword $(subst ., ,$(KERNELRELEASE))),4)
	always := $(dtbo-y)
else
	always-y := $(dtbo-y)
endif

# Bookworm+: the firmware partition is /boot/firmware and /boot/config.txt is a
# symlink to it. sed -i on the symlink would replace it with a regular file that
# the firmware never reads, so edit the real file.
ifeq ($(wildcard /boot/firmware/config.txt),)
    BOOT_CONFIG := /boot/config.txt
else
    BOOT_CONFIG := /boot/firmware/config.txt
endif

all:
	$(MAKE) -C /lib/modules/$(KERNELRELEASE)/build M=$(PWD) modules

# Kernel 6.18 headers no longer build X.dtbo from X-overlay.dts: use dtc
# (kernel 6 and later).
ifeq ($(filter 4 5,$(firstword $(subst ., ,$(KERNELRELEASE)))),)
all: tagtagtag-ears.dtbo

tagtagtag-ears.dtbo: tagtagtag-ears-overlay.dts
	dtc -I dts -O dtb -o $@ $<
endif

clean:
	$(MAKE) -C /lib/modules/$(KERNELRELEASE)/build M=$(PWD) clean

install: tagtagtag-ears.ko tagtagtag-ears.dtbo
	install -o root -m 755 -d /lib/modules/$(KERNELRELEASE)/kernel/input/misc/
	install -o root -m 644 tagtagtag-ears.ko /lib/modules/$(KERNELRELEASE)/kernel/input/misc/
	depmod -a $(KERNELRELEASE)
	install -o root -m 644 tagtagtag-ears.dtbo /boot/overlays/
	sed $(BOOT_CONFIG) -i -e "s/^#dtoverlay=tagtagtag-ears/dtoverlay=tagtagtag-ears/"
	grep -q -E "^dtoverlay=tagtagtag-ears" $(BOOT_CONFIG) || printf "[all]\ndtoverlay=tagtagtag-ears\n" >> $(BOOT_CONFIG)

.PHONY: all clean install
