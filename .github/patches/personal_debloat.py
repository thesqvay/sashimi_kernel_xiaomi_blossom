#!/usr/bin/env python3
import pathlib, re

cfg = pathlib.Path("arch/arm64/configs/blossom_defconfig")
lines = cfg.read_text().splitlines()

drop_exact = {
    "CONFIG_TOUCHSCREEN_HIMAX_CHIPSET=y",
    "CONFIG_TOUCHSCREEN_HIMAX_COMMON=y",
    "CONFIG_TOUCHSCREEN_HIMAX_IC_HX83102=y",
    "CONFIG_TOUCHSCREEN_FTS=y",
    "CONFIG_SERIAL_AMBA_PL011=y",
    "CONFIG_SERIAL_AMBA_PL011_CONSOLE=y",
    "CONFIG_GPIO_PL061=y",
    "CONFIG_RTC_DRV_PL030=y",
    "CONFIG_RTC_DRV_PL031=y",
    "CONFIG_VIRT_WIFI=y",
    "CONFIG_CUSTOM_KERNEL_BAROMETER=y",
    "CONFIG_MTK_BAROHUB=y",
    "CONFIG_PSTORE_CONSOLE=y",
    "CONFIG_PSTORE_PMSG=y",
    "CONFIG_ARM_SCPI_CPUFREQ=y",
    "CONFIG_ARM_SCMI_CPUFREQ=y",
    "CONFIG_ARM_SCMI_PROTOCOL=y",
    "CONFIG_ARM_SCPI_PROTOCOL=y",
    "CONFIG_COMMON_CLK_SCPI=y",
    "CONFIG_DEVFREQ_GOV_PERFORMANCE=y",
    "CONFIG_DEVFREQ_GOV_POWERSAVE=y",
    "CONFIG_DEVFREQ_GOV_USERSPACE=y",
    "CONFIG_DEVFREQ_GOV_PASSIVE=y",
    "CONFIG_USB_CONFIGFS_ACM=y",
    "CONFIG_USB_CONFIGFS_NCM=y",
    "CONFIG_USB_CONFIGFS_ECM=y",
    "CONFIG_USB_CONFIGFS_MASS_STORAGE=y",
    "CONFIG_USB_CONFIGFS_F_HID=y",
    "CONFIG_MTK_GLGHUB=y",
    "CONFIG_EXFAT_FS=y",
    "CONFIG_NLS_ASCII=y",
    "CONFIG_HIDRAW=y",
    "CONFIG_USB_HIDDEV=y",
}

out = []
for line in lines:
    s = line.strip()
    if s in drop_exact:
        sym = s.split('=', 1)[0]
        out.append(f'# {sym} is not set')
        continue
    if s == "CONFIG_LOG_BUF_SHIFT=20":
        out.append("CONFIG_LOG_BUF_SHIFT=18")
    elif s.startswith('CONFIG_CUSTOM_KERNEL_LCM="') and s.endswith('"'):
        panels = s.split('"', 2)[1].split()
        nt_only = [p for p in panels if p.startswith("nt36525b_")]
        out.append(f'CONFIG_CUSTOM_KERNEL_LCM="{" ".join(nt_only)}"')
    else:
        out.append(line)


force_disable = [
    "CONFIG_SEC_NFC",
    "CONFIG_TOUCHSCREEN_CHIPONE",
    "CONFIG_FPC_FINGERPRINT",
    "CONFIG_FOCALTECH_FINGERPRINT",
    "CONFIG_KEYBOARD_ATKBD",
    "CONFIG_SERIO_SERPORT",
    "CONFIG_SERIO_LIBPS2",
    "CONFIG_SERIO",
    "CONFIG_INPUT_JOYSTICK",
    "CONFIG_MAGIC_SYSRQ",
    "CONFIG_XZ_DEC_X86",
    "CONFIG_XZ_DEC_POWERPC",
    "CONFIG_XZ_DEC_IA64",
    "CONFIG_XZ_DEC_SPARC",
    "CONFIG_IP_PNP",
    "CONFIG_IP_PNP_DHCP",
    "CONFIG_IP_PNP_BOOTP",
    "CONFIG_NF_CONNTRACK_AMANDA",
    "CONFIG_NF_CONNTRACK_H323",
    "CONFIG_NF_CONNTRACK_IRC",
    "CONFIG_NF_CONNTRACK_NETBIOS_NS",
    "CONFIG_NF_CONNTRACK_SANE",
    "CONFIG_NF_CONNTRACK_TFTP",
    "CONFIG_NF_NAT_AMANDA",
    "CONFIG_NF_NAT_H323",
    "CONFIG_NF_NAT_IRC",
    "CONFIG_NF_NAT_TFTP",
    "CONFIG_MTK_FINGERPRINT_SUPPORT",
    "CONFIG_TASKSTATS",
    "CONFIG_TASK_XACCT",
    "CONFIG_TASK_IO_ACCOUNTING",
    "CONFIG_ARMV8_DEPRECATED",
    "CONFIG_SWP_EMULATION",
    "CONFIG_CP15_BARRIER_EMULATION",
    "CONFIG_SETEND_EMULATION",
    "CONFIG_NET_IPIP",
    "CONFIG_NET_IPGRE_DEMUX",
    "CONFIG_IP_MROUTE",
    "CONFIG_IP_MROUTE_MULTIPLE_TABLES",
    "CONFIG_IP_PIMSM_V1",
    "CONFIG_IP_PIMSM_V2",
    "CONFIG_IPV6_SIT",
    "CONFIG_IPV6_SIT_6RD",
    "CONFIG_IPV6_MIP6",
    "CONFIG_IPV6_MROUTE",
    "CONFIG_IPV6_PIMSM_V2",
    "CONFIG_CUSE",
    "CONFIG_PPP_BSDCOMP",
    "CONFIG_PPP_DEFLATE",
    "CONFIG_MITIGATE_SPECTRE_BRANCH_HISTORY",
    "CONFIG_BFQ_DEFAULT",
]
existing_syms = {
    l.strip().removeprefix("# ").split("=", 1)[0].split(" ", 1)[0]
    for l in out
}
for sym in force_disable:
    out = [l for l in out if not l.strip().startswith(f"{sym}=")]
    if f"# {sym} is not set" not in out:
        out.append(f"# {sym} is not set")

if "CONFIG_MQ_DEADLINE_DEFAULT=y" not in out:
    out.append("CONFIG_MQ_DEADLINE_DEFAULT=y")
cfg.write_text("\n".join(out) + "\n")
print(f"personal_debloat: applied ({len(lines)} -> {len(out)} lines)")
