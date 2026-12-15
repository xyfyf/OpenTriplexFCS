"""Instruction emulation, synthetic memory only. No real peripheral access."""
from elftools.elf.elffile import ELFFile
from unicorn import UC_TLB_VIRTUAL,Uc,UC_MODE_32,UC_MODE_BIG_ENDIAN,UC_ARCH_PPC,UC_ARCH_ARM,UC_MODE_ARM
from unicorn import ppc_const as p,arm_const as a
import struct,zlib
from pathlib import Path

class Target:
    def __init__(self,path):
        with open(path,"rb") as fp:
            elf=ELFFile(fp)
            self.ppc=elf.header.e_machine=="EM_PPC"
            if elf.little_endian or elf.elfclass!=32:
                raise ValueError("wrong ABI")
            if self.ppc:
                u=Uc(UC_ARCH_PPC,UC_MODE_32|UC_MODE_BIG_ENDIAN)
                u.ctl_set_cpu_model(p.UC_CPU_PPC32_E500MC)
                u.ctl_set_tlb_mode(UC_TLB_VIRTUAL)
                u.reg_write(p.UC_PPC_REG_MSR,u.reg_read(p.UC_PPC_REG_MSR)|0x2000)
                self.sp,self.lr,self.pc=p.UC_PPC_REG_1,p.UC_PPC_REG_LR,p.UC_PPC_REG_PC
            else:
                u=Uc(UC_ARCH_ARM,UC_MODE_ARM|UC_MODE_BIG_ENDIAN)
                u.ctl_set_cpu_model(a.UC_CPU_ARM_CORTEX_R5F)
                u.reg_write(a.UC_ARM_REG_C1_C0_2,0xf00000)
                u.reg_write(a.UC_ARM_REG_FPEXC,0x40000000)
                self.sp,self.lr,self.pc=a.UC_ARM_REG_SP,a.UC_ARM_REG_LR,a.UC_ARM_REG_PC
            u.mem_map(0x10000,0x40000)
            for section in elf.iter_sections():
                if section.header.sh_flags&2 and section.header.sh_type!="SHT_NOBITS":
                    u.mem_write(section.header.sh_addr,section.data())
            self.addr={s.name:s.entry.st_value for s in elf.get_section_by_name(".symtab").iter_symbols()}
            self.u=u
        self.invoke("reset_model")

    def invoke(self,name):
        self.u.reg_write(self.sp,0x4e000)
        self.u.reg_write(self.lr,0x4f000)
        try:
            self.u.emu_start(self.addr[name],0x4f000,timeout=0,count=1800000)
        except Exception:
            print("exception",name,hex(self.u.reg_read(self.pc)))
            raise
        if self.u.reg_read(self.pc)!=0x4f000:raise TimeoutError("instruction cap")


