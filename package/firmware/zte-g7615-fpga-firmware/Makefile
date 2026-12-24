# SPDX-License-Identifier: GPL-2.0-only

include $(TOPDIR)/rules.mk

PKG_NAME:=zte-g7615-fpga-firmware
PKG_VERSION:=20230209
PKG_RELEASE:=1

PKG_FLAGS:=nonshared
PKG_LICENSE:=Proprietary

include $(INCLUDE_DIR)/package.mk

define Package/zte-g7615-fpga-firmware
  SECTION:=firmware
  CATEGORY:=Firmware
  TITLE:=ZTE G7615 V1 external FPGA bitstream
  DEPENDS:=@TARGET_zte
endef

define Package/zte-g7615-fpga-firmware/description
 Bitstream for the external Xilinx Artix-7 FPGA providing the downstream
 FTTR GPON mini-OLT on ZTE ZXHN G7615 V1 boards.
endef

define Build/Compile
endef

define Package/zte-g7615-fpga-firmware/install
	$(INSTALL_DIR) $(1)/lib/firmware/zte
	$(INSTALL_DATA) ./files/fpga_firmware.bin $(1)/lib/firmware/zte/g7615-fpga.bin
endef

$(eval $(call BuildPackage,zte-g7615-fpga-firmware))
