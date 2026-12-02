"""Build isolated Keil A/B live + legacy images; never flash a device."""
import argparse,hashlib,json,shutil,subprocess,tempfile,re
from pathlib import Path
import struct

def main():
    p=argparse.ArgumentParser();p.add_argument('--uv4',required=True);p.add_argument('--output',required=True)
    p.add_argument('--modes',nargs='+',choices=('live','legacy'),default=['live','legacy'])
    a=p.parse_args();source=Path(__file__).resolve().parents[1];out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=True)
    temp=Path(tempfile.mkdtemp(prefix='lzc2_stage2_build_'))/'DOG_0.1A'
    shutil.copytree(source,temp,ignore=shutil.ignore_patterns('Objects','Listings','*.o','*.axf','*.hex','*.bin','*.map','*.lst','*.crf','*.d','__pycache__'))
    project=temp/'MDK-ARM/DOG_0.1.uvprojx';original=project.read_text()
    source_define='<Define>USE_HAL_DRIVER,STM32H750xx</Define>'
    if original.count(source_define)!=1:raise RuntimeError('unexpected compiler defines; refusing ambiguous A/B selection')
    fromelf=Path(a.uv4).resolve().parents[1]/'ARM/ARMCC/bin/fromelf.exe'
    if not fromelf.is_file():raise RuntimeError('ARMCC fromelf required to produce verified flash BIN')
    manifest={'source':str(source),'temporary_build':str(temp),'builds':{}}
    manifest['source_sha256']={str(x.relative_to(source)):hashlib.sha256(x.read_bytes()).hexdigest() for x in source.rglob('*') if x.suffix in ('.c','.h','.uvprojx') and x.is_file()}
    for mode in a.modes:
        for board in ('a','b'):
            tag=mode+'_'+board
            defines='USE_HAL_DRIVER,STM32H750xx,BOARD_IS_A='+str(int(board=='a'))+',CL_LIVE_BENCH='+str(int(mode=='live'))
            project.write_text(original.replace(source_define,'<Define>'+defines+'</Define>'),encoding='utf-8')
            log=out/(tag+'.log')
            flags=getattr(subprocess,'CREATE_NO_WINDOW',0)
            run=subprocess.run([a.uv4,'-b',str(project),'-t','DOG_0.1','-o',str(log)],creationflags=flags,timeout=300)
            content=log.read_text(errors='replace')
            if run.returncode not in (0,1) or '0 Error(s)' not in content: raise RuntimeError(tag+' build failed: '+content[-3000:])
            target=temp/'MDK-ARM/DOG_0.1';hexfile=target/'DOG_0.hex';axf=target/'DOG_0.1.axf'
            if not axf.exists(): axf=target/'DOG_0.1'
            shutil.copy2(hexfile,out/(tag+'.hex'));shutil.copy2(axf,out/(tag+'.axf'))
            binary=out/(tag+'.bin')
            subprocess.run([str(fromelf),'--bin','--output',str(binary),str(axf)],check=True,timeout=30,creationflags=flags)
            image=binary.read_bytes();sp,reset=struct.unpack_from('<II',image)
            valid_stack=(0x20000000<sp<=0x20020000 or 0x24000000<sp<=0x24080000)
            if not (valid_stack and sp%8==0 and reset&1 and 0x08000000<=reset<0x08020000 and len(image)<=0x20000):
                raise RuntimeError('invalid H750 flash image/vector: '+tag)
            entry={'defines':defines,'exit_code':run.returncode,'hex_sha256':hashlib.sha256(hexfile.read_bytes()).hexdigest(),
                   'bin_sha256':hashlib.sha256(image).hexdigest(),'bin_bytes':len(image),'flash_address':'0x08000000',
                   'initial_sp':hex(sp),'reset_vector':hex(reset),'hardware_tested':False,
                   'warnings':re.findall(r'.*warning:.*',content),'memory_summary':re.findall(r'Program Size:.*',content)}
            manifest['builds'][tag]=entry
            (out/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
            print(tag+' built',flush=True)
    print('Artifacts: '+str(out),flush=True)

if __name__=='__main__':main()
