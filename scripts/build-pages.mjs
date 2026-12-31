import {execFileSync} from 'node:child_process';
import {cpSync, mkdirSync, mkdtempSync, readFileSync, rmSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';

const baseline='b9e33e812e51ae0121c8f9faae7c64cf4835c94a';
const here=process.cwd();
const tmp=mkdtempSync(join(tmpdir(),'roboarm-legacy-'));
function git(args,cwd=here){return execFileSync('git',args,{cwd,stdio:['ignore','pipe','inherit']});}
function npm(args,cwd,env=process.env){execFileSync(process.platform==='win32'?'npm.cmd':'npm',args,{cwd,env,stdio:'inherit'});}
try{
  // Build the previous public site from its exact source revision.
  git(['clone','--quiet','--no-local','--no-checkout',here,tmp]);
  git(['checkout','--quiet','--detach',baseline],tmp);
  npm(['ci'],tmp);
  npm(['run','build'],tmp);
  npm(['run','build'],here,{...process.env,VITE_IDENTIFICATION_MODE:'static'});
  const dst=join(here,'browser-check','dist');
  const old=join(tmp,'browser-check','dist');
  const legacy=join(dst,'legacy');
  mkdirSync(legacy,{recursive:true});
  cpSync(old,legacy,{recursive:true});
  // Identical meshes, videos and documentation share the parent via relative HTML URLs
  // only when already built that way; preserve the old artifact's own paths here.
  cpSync(join(tmp,'browser-check','MODEL-LICENSE.txt'),join(legacy,'MODEL-LICENSE.txt'));
  cpSync(join(here,'browser-check','webgl-check.html'),join(dst,'webgl-check.html'));
  if(!readFileSync(join(dst,'index.html'),'utf8').includes('legacy/'))throw Error('Static entry missing legacy route');
}finally{rmSync(tmp,{force:true,recursive:true});}
