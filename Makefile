# SPDX-License-Identifier: GPL-2.0-only
include $(TOPDIR)/rules.mk
include $(INCLUDE_DIR)/kernel.mk

PKG_NAME:=rtl9617c-wfo
PKG_VERSION:=1.0.0
PKG_RELEASE:=14
PKG_LICENSE:=GPL-2.0-only
PKG_BUILD_DEPENDS:=mac80211

include $(INCLUDE_DIR)/package.mk

define Package/rtl9617c-wfo-firmware
  SECTION:=firmware
  CATEGORY:=Firmware
  TITLE:=Realtek Taurus (RTL9617C/9615C/9607DM) Taroko MIPS32 PE Wi-Fi offload firmware
  DEPENDS:=@(TARGET_taurus||TARGET_rtl9617c)
endef

define Package/rtl9617c-wfo-firmware/description
  Bare-metal MIPS32 Packet Engine (PE0/PE1) radio offload firmware
  (rtl9617c/pe-radio-{rx,tx}.bin), compiled strictly from source during package
  build with clang/lld and validated for Taroko ISA compatibility.
endef

define KernelPackage/rtl9617c-wfo
  SUBMENU:=Wireless Drivers
  TITLE:=Realtek Taurus (RTL9617C/9615C/9607DM) Packet Engine WFO accelerator for rtw89
  DEPENDS:=@(TARGET_taurus||TARGET_rtl9617c) +kmod-rtw89 +rtl9617c-wfo-firmware
  FILES:=$(PKG_BUILD_DIR)/kmod/rtl9617c-wfo.ko
  AUTOLOAD:=$(call AutoLoad,61,rtl9617c-wfo)
  KCONFIG:=
endef

define KernelPackage/rtl9617c-wfo/description
  Standalone Wi-Fi Hardware Offload (WFO) accelerator for Realtek
  RTL8852CE / RTL8192XBE radios on Realtek Taurus (RTL9617C/9615C/9607DM) SoCs. Attaches dynamically to
  rtw89 via a pure Linux kernel ABI without leaking mac80211/backports
  structs, supporting full multi-SSID hardware uplink and downlink offload.
endef

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)/kmod $(PKG_BUILD_DIR)/firmware $(PKG_BUILD_DIR)/include
	$(CP) ./kmod/. $(PKG_BUILD_DIR)/kmod/
	$(CP) ./firmware/. $(PKG_BUILD_DIR)/firmware/
	$(CP) ./include/. $(PKG_BUILD_DIR)/include/
endef

define Build/Compile
	+$(KERNEL_MAKE) M="$(PKG_BUILD_DIR)/kmod" modules
	env -u CFLAGS -u ASFLAGS -u LDFLAGS -u CPPFLAGS -u MAKEFLAGS \
		$(MAKE) -C $(PKG_BUILD_DIR)/firmware LINUX_DIR="$(LINUX_DIR)" clean all
endef

define Package/rtl9617c-wfo-firmware/install
	$(INSTALL_DIR) $(1)/lib/firmware/rtl9617c
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/firmware/pe-radio-rx.bin $(1)/lib/firmware/rtl9617c/pe-radio-rx.bin
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/firmware/pe-radio-tx.bin $(1)/lib/firmware/rtl9617c/pe-radio-tx.bin
endef

$(eval $(call BuildPackage,rtl9617c-wfo-firmware))
$(eval $(call KernelPackage,rtl9617c-wfo))
