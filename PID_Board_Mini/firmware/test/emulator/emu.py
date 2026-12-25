"""Runs the compiled firmware.elf in a CPU emulator, with models of the parts around the chip:
LSM6DS3TR-C (SPI1), two MCP4728 (I2C3, I2C2), ADC inputs, radio (USART1), clocks, watchdog.
The models come from the datasheets, so a misread datasheet would pass here. Real hardware still has to confirm it.
Used by run.py."""
import sys,struct,random
from unicorn import *; from unicorn.arm_const import *
from elftools.elf.elffile import ELFFile
ELF=sys.argv[1]; f=ELFFile(open(ELF,'rb')); sym={s.name:s['st_value'] for s in f.get_section_by_name('.symtab').iter_symbols()}
seg=[(s['p_paddr'],s.data()) for s in f.iter_segments() if s['p_type']=='PT_LOAD' and s['p_filesz']]
RCC,PWR,TIM2,SPI1,I2C2,I2C3,US1,EXTI,TAMP,IWDG,A1,A2=0x40021000,0x40007000,0x40000000,0x40013000,0x40005800,0x40007800,0x40013800,0x40010400,0x40002400,0x40003000,0x50000000,0x50000100
GP={'A':0x48000000,'B':0x48000400,'C':0x48000800,'F':0x48001400}
R=[UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3,UC_ARM_REG_R4,UC_ARM_REG_R5,UC_ARM_REG_R6,UC_ARM_REG_R7,UC_ARM_REG_R8,UC_ARM_REG_R9,UC_ARM_REG_R10,UC_ARM_REG_R11,UC_ARM_REG_R12,UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC,UC_ARM_REG_XPSR]
class Dac:
    def __init__(s,virgin=True):
        s.ee=[(1,0,1,0)]*4 if virgin else [(0,0,0,2048)]*4; s.reg=list(s.ee); s.ee_writes=0; s.fast=0
    def write(s,b):
        if len(b)==1 and b[0]>>5==4: s.reg=[((b[0]>>(3-c))&1,)+s.reg[c][1:] for c in range(4)]; return
        if b[0]>>6==0 and len(b)==8:
            for c in range(4): s.reg[c]=(s.reg[c][0],b[2*c]>>4&3,s.reg[c][2],(b[2*c]&15)<<8|b[2*c+1])
            s.fast+=1; return
        if b[0]>>3==0b01010:
            assert (b[0]>>1&3)*0+len(b)==9,b; assert not b[0]&1
            for c in range(4): h,l=b[1+2*c],b[2+2*c]; s.ee[c]=s.reg[c]=(h>>7,h>>5&3,h>>4&1,(h&15)<<8|l)
            s.ee_writes+=1; return
        raise Exception('bad DAC command '+b.hex())
    def read(s):
        o=b''
        for c in range(4):
            for q in (s.reg[c],s.ee[c]): o+=bytes([0xC0|c<<4,q[0]<<7|q[1]<<5|q[2]<<4|q[3]>>8,q[3]&255])
        return o
    def volts(s,vdd): return [ (vdd*q[3]/4096 if q[0]==0 else 2.048*q[3]/4096*(1+q[2])) for q in s.reg]
class Emu:
    def __init__(s,virgin=True,imu=True,dac=(1,1),bkp=0):
        u=s.u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS); u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        u.mem_map(0x08000000,0x20000); u.mem_map(0,0x20000); u.mem_map(0x20000000,0x8000); u.mem_map(0x1FFF0000,0x10000); u.mem_map(0x40000000,0x30000); u.mem_map(0x48000000,0x2000); u.mem_map(0x50000000,0x1000); u.mem_map(0xE0000000,0x100000)
        for a,d in seg: u.mem_write(a,d); u.mem_write(a-0x08000000,d)
        u.mem_write(0x1FFF0000,struct.pack('<II',0x20002000,0x1FFF0101)+b'\0'*0xF8+b'\xfe\xe7')
        s.t=0.0; s.dacs={I2C3:Dac(virgin),I2C2:Dac(virgin)}; s.dead={I2C3:not dac[0],I2C2:not dac[1]}
        s.i2c={I2C3:None,I2C2:None}; s.imu=imu; s.ireg=bytearray(128); s.ireg[0x0F]=0x6A; s.cs=1; s.spi=[]; s.miso=0; s.gyro=(0,0,0); s.acc=(0,0,1.0); s.uart=[]; s.reset=False; s.text=''; s.kicks=0; s.wdg=[]
        s.volt={(1,3):1.5,(1,5):1.5,(2,15):1.5,(1,4):2.5,(1,12):16/11,(1,15):0.1}; s.irqs=0; s.next_imu=0; s.next_i2c=0; s.next_u=0; s.next_tick=0; s.log=[]
        u.mem_write(TAMP+0x100,struct.pack('<I',bkp)); s.w(RCC,0x500); u.mem_write(I2C2+0x18,b'\1\0\0\0'); u.mem_write(I2C3+0x18,b'\1\0\0\0')
        H=lambda k,f,l:[u.hook_add(k,f,begin=x,end=x+3) for x in l]
        H(UC_HOOK_MEM_READ,s.rd,[RCC,RCC+8,RCC+0x94,RCC+0x98,A1,A2,A1+0x40,A2+0x40,A1+8,A2+8,SPI1+8,SPI1+0xC,US1+0x1C,US1+0x24,I2C2+0x24,I2C3+0x24,IWDG+0xC])
        H(UC_HOOK_MEM_WRITE,s.wr,[g+o for g in GP.values() for o in(0x18,0x28)]+[SPI1+0xC,IWDG,EXTI+0x14]+[x+o for x in(I2C2,I2C3) for o in(0,4,0x1C,0x28)])
        H(UC_HOOK_MEM_READ,s.srd,[0xE000E018,0xE0001004]); H(UC_HOOK_MEM_WRITE,s.swr,[0xE000ED0C]+[0xE000E100+4*i for i in range(8)]+[0xE000E180+4*i for i in range(8)])
        u.hook_add(UC_HOOK_MEM_INVALID,lambda u,k,a,z,v,d:print('INVALID %x pc %x'%(a,u.reg_read(UC_ARM_REG_PC))) or False)
        o=[k for k in sym if k.startswith('_ZN3Out5writeEPKh')]
        if o: u.hook_add(UC_HOOK_CODE,s.out,begin=sym[o[0]]&~1,end=sym[o[0]]&~1)
        s.cyc=0; s.quota=0; u.hook_add(UC_HOOK_BLOCK,s.blk)
        sp,pc=struct.unpack('<II',bytes(u.mem_read(0x08000000,8))); u.reg_write(UC_ARM_REG_SP,sp); s.pc=pc
        u.reg_write(UC_ARM_REG_FPEXC,0x40000000)
    def blk(s,u,a,z,d):   # pause only between blocks: Unicorn loses its place inside an IT block
        s.cyc+=z*0.6
        if s.quota and s.cyc>=s.quota: u.emu_stop()
    def r(s,a): return struct.unpack('<I',bytes(s.u.mem_read(a,4)))[0]
    def w(s,a,v): s.u.mem_write(a,struct.pack('<I',v&0xffffffff))
    def out(s,u,a,z,d): s.text+=bytes(u.mem_read(u.reg_read(R[1]),u.reg_read(R[2]))).decode()
    def rd(s,u,k,a,z,v,d):
        if a==RCC: x=s.r(RCC); s.w(RCC,x&~0x2020400|(x&0x100)<<2|(x&0x10000)<<1|(x&0x1000000)<<1)
        elif a==RCC+8: x=s.r(a); s.w(a,x&~12|(x&3)<<2)
        elif a==RCC+0x98: x=s.r(a); s.w(a,x&~2|(x&1)<<1)
        elif a==RCC+0x94: x=s.r(a); s.w(a,x&~2|(x&1)<<1)
        elif a in(A1,A2): s.w(a,1|4)
        elif a in(A1+0x40,A2+0x40): s.w(a,int(s.volt[(1 if a<A2 else 2,s.r(a-0x40+0x30)>>6&31)]/3.3*65520+random.gauss(0,8)))
        elif a in(A1+8,A2+8): s.w(a,s.r(a)&~0x80000004)
        elif a==SPI1+8: s.w(a,3)
        elif a==SPI1+0xC: u.mem_write(a,bytes([s.miso]))
        elif a==US1+0x1C: s.w(a,s.r(a)|0x6000C0)
        elif a==US1+0x24: s.w(US1+0x1C,s.r(US1+0x1C)&~0x20)
        elif a in(I2C2+0x24,I2C3+0x24): b=a-0x24; s.w(b+0x18,s.r(b+0x18)&~4)
        elif a==IWDG+0xC: s.w(a,0)
    def wr(s,u,k,a,z,v,d):
        v&=0xffffffff
        for n,g in GP.items():
            if a==g+0x18 or a==g+0x28:
                x=s.r(g+0x14); x=(x&~(v>>16)|(v&0xffff)) if a==g+0x18 else x&~v; s.w(g+0x14,x)
                if n=='A' and a==g+0x18:
                    if v>>16&16: s.cs=0; s.spi=[]
                    if v&16: s.cs=1
        if a==SPI1+0xC and not s.cs:
            s.spi.append(v&255); n=len(s.spi); reg=s.spi[0]&127; s.miso=0
            if n>1 and s.imu:
                if s.spi[0]&128: s.miso=s.ireg[reg+n-2]
                else: s.ireg[reg+n-2]=v&255 if reg+n-2!=0x12 else v&254
        elif a==IWDG: s.wdg.append((s.t,v)) if v!=0xAAAA else None; s.kicks+=v==0xAAAA; s.lastkick=s.t
        elif a==EXTI+0x14: s.clr=(a,s.r(a)&~v)
        for b in(I2C2,I2C3):
            if a==b+4 and v&0x2000:
                assert v&0x3FE==0xC0 and v&1<<25 and s.r(b)&1,'I2C address/autoend'
                s.i2c[b]={'rd':v>>10&1,'n':v>>16&255,'i':0,'d':b'','stop':0}
                if s.i2c[b]['rd']: s.i2c[b]['d']=s.dacs[b].read()
            elif a==b+0x28 and s.i2c[b]: s.i2c[b]['d']+=bytes([v&255]); s.i2c[b]['tx']=0; s.w(b+0x18,s.r(b+0x18)&~2)
            elif a==b+0x1C: s.w(b+0x18,s.r(b+0x18)&~(v&0x3F38))
            elif a==b and not v&1: s.i2c[b]=None; s.w(b+0x18,1)
    def srd(s,u,k,a,z,v,d):
        if a==0xE0001004 and s.r(0xE0001000)&1 and s.r(0xE000EDFC)>>24&1: s.w(a,int(s.t*170e6))
        if a==0xE000E018: s.w(a,169999-int((s.t*1e3%1)*170000))
    def swr(s,u,k,a,z,v,d):
        if a==0xE000ED0C and v&4: s.reset=True; u.emu_stop()
        if 0xE000E100<=a<0xE000E120: s.en=getattr(s,'en',{}); s.en[a]=s.en.get(a,0)|v
        if 0xE000E180<=a<0xE000E1A0: s.en=getattr(s,'en',{}); s.en[a-0x80]=s.en.get(a-0x80,0)&~v
    def enabled(s,n): return getattr(s,'en',{}).get(0xE000E100+n//32*4,0)>>(n%32)&1
    def call(s,addr,*args,limit=3000000):
        ctx=s.u.context_save(); sp0=s.u.reg_read(UC_ARM_REG_SP)
        s.u.reg_write(UC_ARM_REG_SP,(sp0-64)&~7); s.u.reg_write(UC_ARM_REG_LR,0x1FFF0201)
        for r,v in zip(R,args): s.u.reg_write(r,v)
        s.u.emu_start(addr|1,0x1FFF0200); assert s.reset or s.u.reg_read(UC_ARM_REG_PC)&~1==0x1FFF0200,'handler stuck %x'%s.u.reg_read(UC_ARM_REG_PC)
        s.u.context_restore(ctx)
    def irq(s,name): s.irqs+=1; s.call(sym[name])
    def pump(s):
        if s.u.reg_read(UC_ARM_REG_PRIMASK)&1: return
        while s.t>=s.next_tick:
            s.next_tick+=1e-3
            if s.r(0xE000E010)&1: s.irq('SysTick_Handler')
        if s.t>=s.next_i2c:
            s.next_i2c=s.t+23e-6
            for b,n,h in((I2C3,92,'I2C3_EV_IRQHandler'),(I2C2,33,'I2C2_EV_IRQHandler')):
                x=s.i2c[b]
                if not x: continue
                isr=s.r(b+0x18)
                if s.dead[b]:
                    if not x['stop']: isr|=0x10; x['stop']=1
                    else: isr|=0x20; s.i2c[b]=None
                elif x['rd']:
                    if x['i']<x['n']: s.w(b+0x24,x['d'][x['i']]); x['i']+=1; isr|=4
                    else: isr|=0x20; s.i2c[b]=None
                elif len(x['d'])<x['n']: isr|=2
                else: isr|=0x20; s.dacs[b].write(x['d']); s.i2c[b]=None
                s.w(b+0x18,isr); assert s.enabled(n); s.irq(h)
        if s.imu and s.ireg[0x0D]&2 and s.ireg[0x11]>>4==8 and s.t>=s.next_imu:
            s.next_imu=s.t+602e-6
            g=lambda x:int(x/0.07+random.gauss(0,1.2)); c=lambda x:int(x/0.244e-3+random.gauss(0,8))
            s.ireg[0x22:0x2E]=struct.pack('<6h',*[g(x) for x in s.gyro],*[c(x) for x in s.acc])
            if s.r(EXTI)>>2&1 and s.r(EXTI+8)>>2&1 and s.enabled(8):
                s.w(EXTI+0x14,4); s.irq('EXTI2_IRQHandler'); s.w(EXTI+0x14,0)
        if s.uart and s.t>=s.next_u and s.enabled(37) and s.r(US1)&4 and s.r(US1)&1:
            s.next_u=s.t+24e-6; s.w(US1+0x24,s.uart.pop(0)); s.w(US1+0x1C,s.r(US1+0x1C)|0x20); s.irq('USART1_IRQHandler')
    def run(s,sec,N=600):
        end=s.t+sec
        while s.t<end and not s.reset:
            s.cyc=0; s.quota=N; s.u.emu_start(s.pc|1,0xFFFFFFFE); s.quota=0; s.pc=s.u.reg_read(UC_ARM_REG_PC); s.t+=s.cyc/170e6
            if 0x1FFF0100<=s.pc<0x1FFF0110: s.rom=True; return
            if s.reset: return
            s.pump()
        return s
    def cmd(s,c):
        s.text=''; a=0x20007000-0; L=[v for x,v in sym.items() if x.startswith('_ZZ4loopE4line')][0]; s.u.mem_write(L,c.encode()+b'\0'); k=[x for x in sym if x.startswith('_ZL7commandPc')][0]
        u=s.u; pc=s.pc; s.t0=s.t
        s.call(sym[k],L); s.pc=pc; return s.text
    def us(s): return [s.r(TIM2+0x34+4*i)/170 for i in range(4)]
    def hold(s): return 'run' if not s.r(GP['B']+0x14)>>12&1 else 'held'
def crc(b):
    c=0
    for x in b:
        c^=x
        for _ in range(8): c=(c<<1^0xD5 if c&128 else c<<1)&255
    return c
def frame(ch):
    v=sum(c<<(11*i) for i,c in enumerate(ch)); p=b'\x16'+v.to_bytes(22,'little'); return b'\xC8\x18'+p+bytes([crc(p)])
