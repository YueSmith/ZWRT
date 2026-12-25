# SPDX-License-Identifier: GPL-2.0-only
include $(TOPDIR)/rules.mk

PKG_NAME:=zte-g7615-oltd
PKG_VERSION:=1.0.0
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-only

PKG_FILE_DEPENDS:=$(CURDIR)/src $(CURDIR)/files

include $(INCLUDE_DIR)/package.mk

define Package/zte-g7615-oltd
  SECTION:=net
  CATEGORY:=Network
  SUBMENU:=PON & Optical
  TITLE:=ZTE G7615 V1 external-FPGA native GPON OLT daemon
  DEPENDS:=@TARGET_zte +kmod-zte-g7615-fpga
endef

define Package/zte-g7615-oltd/description
  Native 64-bit userspace OLT daemon for the ZTE G7615 V1 external Xilinx
  FPGA. Replaces the vendor 32-bit xpondrv baseband stack: initializes the
  FPGA PON MAC through /dev/peripheral, runs standard GPON discovery,
  ranging, PLOAM configuration, hardware DBA/T-CONT/GEM setup and baseline
  OMCI provisioning over mini-olt, and owns the TX gate via a kernel
  fail-safe laser lease.
endef

define Package/zte-g7615-oltd/conffiles
/etc/config/zte_g7615_oltd
endef

TARGET_CFLAGS += -std=gnu11 -Wall -Wextra -Os -ffunction-sections -fdata-sections
TARGET_LDFLAGS += -Wl,--gc-sections

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

define Build/Compile
	$(TARGET_CC) $(TARGET_CFLAGS) \
		$(PKG_BUILD_DIR)/zte_g7615_oltd.c \
		$(PKG_BUILD_DIR)/g7615_hal.c \
		$(PKG_BUILD_DIR)/oltd_omci.c \
		$(PKG_BUILD_DIR)/loid_auth.c \
		$(TARGET_LDFLAGS) -o $(PKG_BUILD_DIR)/zte-g7615-oltd
endef

define Package/zte-g7615-oltd/install
	$(INSTALL_DIR) $(1)/usr/sbin $(1)/etc/init.d $(1)/etc/config $(1)/etc/uci-defaults
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/zte-g7615-oltd $(1)/usr/sbin/zte-g7615-oltd
	$(INSTALL_BIN) ./files/zte-g7615-oltd.init $(1)/etc/init.d/zte-g7615-oltd
	$(INSTALL_CONF) ./files/zte_g7615_oltd.config $(1)/etc/config/zte_g7615_oltd
	$(INSTALL_BIN) ./files/96_zte-g7615-bridge $(1)/etc/uci-defaults/96_zte-g7615-bridge
	$(INSTALL_BIN) ./files/97_zte-g7615-no-dhcp $(1)/etc/uci-defaults/97_zte-g7615-no-dhcp
endef

$(eval $(call BuildPackage,zte-g7615-oltd))
