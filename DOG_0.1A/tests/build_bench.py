"""Build isolated Keil A/B live + legacy images; never flash a device."""
import argparse,hashlib,json,shutil,subprocess,tempfile,re
from pathlib import Path
import xml.etree.ElementTree as ET

def main():
    p=argparse.ArgumentParser();p.add_argument('--uv4',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();source=Path(__file__).resolve().parents[1];out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=True)
    temp=Path(tempfile.mkdtemp(prefix='lzc2_stage2_build_'))/'DOG_0.1A'
    shutil.copytree(source,temp,ignore=shutil.ignore_patterns('Objects','Listings','*.o','*.axf','*.hex','*.bin','*.map','*.lst','*.crf','*.d','__pycache__'))
    project=temp/'MDK-ARM/DOG_0.1.uvprojx';original=project.read_text()
    manifest={'source':str(source),'temporary_build':str(temp),'builds':{}}
    manifest['source_sha256']={str(x.relative_to(source)):hashlib.sha256(x.read_bytes()).hexdigest() for x in source.rglob('*') if x.suffix in ('.c','.h','.uvprojx') and x.is_file()}
    for mode in ('live','legacy'):
        for board in ('a','b'):
            tag=mode+'_'+board
            defines='USE_HAL_DRIVER,STM32H750xx,BOARD_IS_A='+str(int(board=='a'))+',CL_LIVE_BENCH='+str(int(mode=='live'))
            project.write_text(original.replace('<Define>USE_HAL_DRIVER,STM32H750xx</Define>','<Define>'+defines+'</Define>'),encoding='utf-8')
            log=out/(tag+'.log')
            flags=getattr(subprocess,'CREATE_NO_WINDOW',0)
            run=subprocess.run([a.uv4,'-b',str(project),'-t','DOG_0.1','-o',str(log)],creationflags=flags,timeout=300)
            content=log.read_text(errors='replace')
            if '0 Error(s)' not in content: raise RuntimeError(tag+' build failed: '+content[-3000:])
            target=temp/'MDK-ARM/DOG_0.1';hexfile=target/'DOG_0.hex';axf=target/'DOG_0.1.axf'
            if not axf.exists(): axf=target/'DOG_0.1'
            shutil.copy2(hexfile,out/(tag+'.hex'));shutil.copy2(axf,out/(tag+'.axf'))
            entry={'defines':defines,'exit_code':run.returncode,'hex_sha256':hashlib.sha256(hexfile.read_bytes()).hexdigest()}
            manifest['builds'][tag]=entry
            (out/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
            print(tag+' built',flush=True)
    print('Artifacts: '+str(out),flush=True)

if __name__=='__main__':main()
