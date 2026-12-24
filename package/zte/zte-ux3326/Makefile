# SPDX-License-Identifier: GPL-2.0-only
include $(TOPDIR)/rules.mk

PKG_NAME:=zte-ux3326
PKG_VERSION:=1.0.0
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-only

PKG_FILE_DEPENDS:=$(CURDIR)/src $(CURDIR)/files

include $(INCLUDE_DIR)/package.mk

define Package/zte-ux3326
  SECTION:=net
  CATEGORY:=Network
  TITLE:=ZTE G7615 V1 downstream UX3326 BOSA control tool
  DEPENDS:=@TARGET_zte
endef

define Package/zte-ux3326/description
  Userspace controller for the ZTE G7615 V1 downstream UX3326 GPON BoB on
  I2C1. Loads the board's own 1344-byte calibration blob read-only from the
  preserved parameter-tags JFFS2 partition, initializes the 40-byte static
  register block, decodes live DDM temperature/VCC/bias/TX power, and gates
  the downstream TX path through the FPGA dtx_tx_cfg register.
endef

define Package/zte-ux3326/conffiles
/etc/config/zte_ux3326
endef

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

define Build/Compile
	$(TARGET_CC) $(TARGET_CFLAGS) -std=gnu11 -Wall -Wextra -Os \
		$(PKG_BUILD_DIR)/zte-ux3326.c $(TARGET_LDFLAGS) \
		-o $(PKG_BUILD_DIR)/zte-ux3326
endef

define Package/zte-ux3326/install
	$(INSTALL_DIR) $(1)/usr/sbin $(1)/etc/init.d $(1)/etc/config
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/zte-ux3326 $(1)/usr/sbin/zte-ux3326
	$(INSTALL_BIN) ./files/zte-ux3326.init $(1)/etc/init.d/zte-ux3326
	$(INSTALL_CONF) ./files/zte_ux3326.config $(1)/etc/config/zte_ux3326
endef

$(eval $(call BuildPackage,zte-ux3326))
