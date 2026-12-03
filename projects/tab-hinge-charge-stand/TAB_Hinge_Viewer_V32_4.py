"""V32.4 collaboration and compact refinement extension of tested V32.3."""
from pathlib import Path
import argparse, copy, hashlib, json, math, os, queue, shutil, subprocess, sys, tempfile, threading, uuid, zipfile
from datetime import datetime, timezone
import tkinter as tk
from tkinter import ttk, filedialog, messagebox, simpledialog
import numpy as np
import TAB_Hinge_Viewer_V32_3 as core

VERSION = 'V32.4'
CSV = 'TAB_Hinge_Section.csv'
PROJECT_FILES = (CSV, 'TAB_Hinge_Groups_V32.json', 'TAB_Hinge_Designs_V32.json',
    'TAB_Hinge_V32_Settings.json', 'TAB_Hinge_Geometry_Presets_V32.json',
    'TAB_Hinge_Boundary_Presets_V32.json', 'TAB_Hinge_Label_Layout_V32.json')
REPORT_FILES = ('bug_report.json', 'bug_screenshot.png')
MAX_FILE = 64 * 1024 * 1024
MAX_TOTAL = 128 * 1024 * 1024
LIB_DIR = 'designs'


def json_bytes(obj):
    return json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False).encode('utf-8')


def digest(data):
    return hashlib.sha256(data).hexdigest()


def checked_json(data):
    def bad(value): raise ValueError('Nonfinite JSON value: '+value)
    return json.loads(data.decode('utf-8-sig'), parse_constant=bad)


def check_project_payload(files):
    if CSV not in files: raise ValueError('Project has no section CSV.')
    from io import BytesIO
    df = core.pd.read_csv(BytesIO(files[CSV]))
    if not {'CurveID','X','Y'} <= set(df.columns) or df.empty or df['CurveID'].isna().any():
        raise ValueError('CSV must contain CurveID, X and Y rows.')
    if not np.isfinite(df[['X','Y']].to_numpy(float)).all(): raise ValueError('Invalid CSV coordinates.')
    ids = set(map(str,df['CurveID'].unique()))
    for name,data in files.items():
        if not name.endswith('.json'): continue
        obj=checked_json(data)
        if not isinstance(obj,dict): raise ValueError(f'{name}: expected JSON object.')
        if name == PROJECT_FILES[1]:
            if obj.get('geometry_hash') != digest(files[CSV]) or obj.get('scale') != core.SCALE:
                raise ValueError('Saved project does not match CSV hash or scale.')
            a=obj.get('assignments',{})
            if set(a)!=ids or any(v not in core.COLORS for v in a.values()) or not set(obj.get('deleted',[]))<=ids:
                raise ValueError('Saved curve assignments do not match CSV.')
            if obj.get('mechanism'):
                m=obj['mechanism'];core.Mechanism(m['mode'],m['points'])
        if name == PROJECT_FILES[2]:
            if not isinstance(obj.get('designs'),list): raise ValueError('Invalid candidate library.')
            for d in obj['designs']: validate_candidate(d)
        if name == PROJECT_FILES[3]: core.upgrade32(copy.deepcopy(obj))
    return ids


def export_project(folder, output, report=None):
    folder,output=Path(folder),Path(output)
    files={n:(folder/n).read_bytes() for n in PROJECT_FILES if (folder/n).is_file()}
    if report: files.update({n:b for n,b in report.items() if n in REPORT_FILES})
    if any(len(v)>MAX_FILE for v in files.values()) or sum(map(len,files.values()))>MAX_TOTAL: raise ValueError('Project exceeds export size limit.')
    check_project_payload(files)
    manifest={'format':'tab-hinge-project','schema':1,'version':VERSION,'files':{n:digest(b) for n,b in files.items()}}
    with tempfile.NamedTemporaryFile(dir=output.parent,suffix='.zip',delete=False) as temp: tmp=Path(temp.name)
    try:
        with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
            z.writestr('manifest.json',json_bytes(manifest))
            for n,b in files.items(): z.writestr(n,b)
        os.replace(tmp,output)
    finally: tmp.unlink(missing_ok=True)
    return output


def read_project(archive):
    allowed=set(PROJECT_FILES+REPORT_FILES+('manifest.json',))
    with zipfile.ZipFile(archive) as z:
        infos=z.infolist();names=[i.filename for i in infos]
        if len(names)!=len(set(names)) or not set(names)<=allowed or 'manifest.json' not in names:
            raise ValueError('Unexpected, duplicate or unsafe archive entries.')
        if any(i.file_size>MAX_FILE for i in infos) or sum(i.file_size for i in infos)>MAX_TOTAL: raise ValueError('Archive exceeds size limit.')
        manifest=checked_json(z.read('manifest.json'))
        if not isinstance(manifest,dict) or manifest.get('format')!='tab-hinge-project' or manifest.get('schema')!=1:
            raise ValueError('Unsupported project ZIP format.')
        expected=manifest.get('files')
        if not isinstance(expected,dict) or set(expected)!=set(names)-{'manifest.json'}: raise ValueError('Incomplete project manifest.')
        files={n:z.read(n) for n in expected}
        if any(digest(b)!=expected[n] for n,b in files.items()): raise ValueError('Project checksum mismatch.')
    check_project_payload(files)
    return files


def import_project(archive,destination):
    destination=Path(destination)
    if destination.exists(): raise ValueError('Choose a new folder; existing projects are never overwritten.')
    files=read_project(archive)
    destination.parent.mkdir(parents=True,exist_ok=True)
    staging=Path(tempfile.mkdtemp(prefix='.tab-import-',dir=destination.parent))
    try:
        for n,b in files.items(): (staging/n).write_bytes(b)
        if destination.exists(): raise ValueError('Destination already exists.')
        staging.rename(destination)
    finally:
        if staging.exists(): shutil.rmtree(staging)
    return destination


def validate_candidate(d):
    if not isinstance(d,dict) or not isinstance(d.get('name'),str) or not d['name'].strip(): raise ValueError('Invalid candidate name.')
    if d.get('mode') not in core.JOINTS or set(d.get('points',{}))!=set(core.JOINTS[d['mode']]): raise ValueError('Invalid candidate topology or joints.')
    core.Mechanism(d['mode'],d['points'])
    r=d.get('metrics'); b=r.get('best') if isinstance(r,dict) else None
    if not isinstance(b,dict) or not isinstance(r.get('settings'),dict) or any(k not in b for k in ('safe','clear','quality')) or 'hits' not in r:
        raise ValueError('Candidate lacks scan metrics.')
    for v in (b['safe'],b['clear'],b['quality'],r['hits']):
        if v is not None and (not isinstance(v,(int,float)) or not math.isfinite(v)): raise ValueError('Invalid candidate metric.')
    if not isinstance(d.get('signature'),str): raise ValueError('Missing candidate signature.')
    # Validate fields the existing candidate loader and comparison UI require.
    if not {'direction','first','stopped'}<=set(b) or not {'target','threshold','unassigned','seam'}<=set(r['settings']):
        raise ValueError('Candidate is missing required motion settings or metrics.')
    st=r['settings']
    for key in ('target','threshold'):
        if not isinstance(st[key],(int,float)) or not math.isfinite(st[key]):raise ValueError('Nonfinite motion setting.')
    if not 0<st['target']<=180 or st['threshold']<0:raise ValueError('Invalid opening target or clearance.')
    if st.get('drive_coordinate')=='TAB':
        try:lo,hi,step=map(float,(st['lo'],st['hi'],st['step']))
        except (KeyError,ValueError,TypeError):raise ValueError('Missing motion range.')
        if not -180<=lo<=0<=hi<=180 or not .1<=step<=10:raise ValueError('Invalid motion range.')
    core.normalized_planes(d['mode'],st.get('planes'));core.normalize_clearances(d['mode'],st.get('pair_clearances'))
    if b['first'] is not None and (not isinstance(b['first'],dict) or not {'groups','angle'}<=set(b['first'])):raise ValueError('Invalid first failure.')
    return d


def shared_record(d,geometry_hash):
    validate_candidate(d)
    if d['mode']!='4-bar': raise ValueError('Shared library currently supports four-bars.')
    if d.get('shared_id'):raise ValueError('Already shared; save a revision with a new name to publish again.')
    p=d.get('geometry_snapshot')
    if not isinstance(p,dict) or p.get('geometry_hash')!=geometry_hash or p.get('scale')!=core.SCALE:
        raise ValueError('Save a fresh candidate with its geometry snapshot first.')
    # Do not send detailed diagnostic marks, WKT, or raw vehicle CSV.
    r=copy.deepcopy(d['metrics']);r.pop('marks',None)
    candidate=copy.deepcopy(d);candidate['metrics']=r;candidate['shortlist']=False
    record={'format':'tab-hinge-candidate','schema':1,'geometry_hash':geometry_hash,'scale':core.SCALE,
            'created':datetime.now(timezone.utc).isoformat(),'candidate':candidate}
    record['id']=digest(json_bytes(candidate))
    return record


def merge_shared(local,records,geometry_hash,validator=lambda d:None):
    result=copy.deepcopy(local); names={d['name'] for d in result};known={d.get('shared_id') for d in result}
    for d in result:
        try:known.add(shared_record(d,geometry_hash)['id'])
        except (ValueError,TypeError,KeyError):pass
    added=0;skipped=[]
    for rec in records:
        try:
            if not isinstance(rec,dict) or rec.get('format')!='tab-hinge-candidate' or rec.get('schema')!=1:raise ValueError('Unsupported candidate format.')
            if rec.get('geometry_hash')!=geometry_hash or rec.get('scale')!=core.SCALE:raise ValueError('Different geometry or scale.')
            d=copy.deepcopy(rec['candidate']);validate_candidate(d)
            if d['mode']!='4-bar' or rec.get('id')!=digest(json_bytes(d)):raise ValueError('Invalid topology or checksum.')
            if rec['id'] in known:continue
            validator(d)
            name=d['name'];n=2
            while d['name'] in names:d['name']=f'{name} (shared {n})';n+=1
            d['shared_id']=rec['id'];d['signature']='V32.4_SHARED_RESCAN_REQUIRED';d['shortlist']=False
            result.append(d);known.add(rec['id']);names.add(d['name']);added+=1
        except (ValueError,TypeError,KeyError,AttributeError,OverflowError) as e:skipped.append(str(e))
    return result,added,skipped


def git(repo,*args):
    env=dict(os.environ,GIT_TERMINAL_PROMPT='0')
    p=subprocess.run(['git','-C',str(repo),*args],capture_output=True,text=True,timeout=60,env=env)
    if p.returncode:raise ValueError((p.stderr or p.stdout or 'Git command failed').strip())
    return p.stdout.strip()


def check_repo(repo):
    repo=Path(repo).resolve()
    if Path(git(repo,'rev-parse','--show-toplevel')).resolve()!=repo:raise ValueError('Select the root of a dedicated library clone.')
    remote=git(repo,'remote','get-url','origin')
    from urllib.parse import urlsplit
    if remote.startswith('git@github.com:'): path=remote.split(':',1)[1]
    else:
        u=urlsplit(remote)
        if u.hostname!='github.com' or u.scheme not in ('https','ssh'):raise ValueError('Use a GitHub HTTPS or SSH remote.')
        path=u.path.lstrip('/')
    path=path.removesuffix('.git').rstrip('/').lower()
    if len(path.split('/'))!=2 or path=='axelpengineering/axelpengineering':raise ValueError('Use a dedicated GitHub design-library repository, not the public portfolio.')
    if git(repo,'status','--porcelain'):raise ValueError('Library clone has uncommitted changes. Commit or resolve them first.')
    return remote


def pull_library(repo):
    check_repo(repo);git(repo,'pull','--ff-only')
    directory=Path(repo)/LIB_DIR
    records=[];errors=[]
    if directory.is_symlink():raise ValueError('Library directory must not be a symbolic link.')
    for f in sorted(directory.glob('*.json'))[:2000]:
        try:
            if f.is_symlink() or f.stat().st_size>MAX_FILE:raise ValueError('Unsafe candidate file.')
            records.append(checked_json(f.read_bytes()))
        except (OSError,ValueError) as e:errors.append(f'{f.name}: {e}')
    return records,errors


def publish_library(repo,record):
    check_repo(repo);git(repo,'pull','--ff-only')
    directory=Path(repo)/LIB_DIR
    if directory.is_symlink():raise ValueError('Library directory must not be a symbolic link.')
    directory.mkdir(exist_ok=True)
    name=record['id']+'.json'
    if len(record['id'])!=64 or any(c not in '0123456789abcdef' for c in record['id']):raise ValueError('Invalid design ID.')
    dest=directory/name
    if dest.exists():
        if dest.is_symlink():raise ValueError('Unsafe library file.')
        old=checked_json(dest.read_bytes())
        if old.get('id')!=record['id'] or digest(json_bytes(old.get('candidate')))!=record['id']:raise ValueError('Existing design ID conflict.')
        git(repo,'push')  # also retry an existing unpushed local commit
        return 'Already present (synchronized)'
    dest.write_bytes(json_bytes(record))
    git(repo,'add','--',f'{LIB_DIR}/{name}')
    git(repo,'commit','-m','Share four-bar candidate '+record['id'][:12],'--',f'{LIB_DIR}/{name}')
    git(repo,'push')  # no force; if rejected, preserve commit for manual reconciliation
    return 'Published '+record['id'][:12]


def zoom_limits(limits,factor,center=None):
    a,b=map(float,limits);center=(a+b)/2 if center is None else float(center)
    if not all(map(math.isfinite,(a,b,center,factor))) or factor<=0:raise ValueError('Invalid zoom.')
    return center+(a-center)*factor,center+(b-center)*factor


def shape_points(kind,center,width,height,config):
    center=np.asarray(center,float);width=float(width);height=float(height)
    if center.shape!=(2,) or not np.isfinite(center).all() or not all(math.isfinite(x) and x>0 for x in (width,height)):raise ValueError('Enter finite coordinates and positive dimensions.')
    if kind=='Rectangle': points=center+np.array([[-width,-height],[width,-height],[width,height],[-width,height]])/2
    elif kind=='Ellipse':
        a=np.linspace(0,2*np.pi,64,endpoint=False);points=center+np.column_stack([np.cos(a)*width/2,np.sin(a)*height/2])
    else:raise ValueError('Unknown shape type.')
    return core.drawing(points,config).tolist()


def compact_search(m,settings,geo,budget=24,step=10.,seed=42,locks=None,cancel=None,progress=lambda n,k:None):
    """Local mixed scale/pivot search; every accepted candidate passes the fine scan."""
    if not 1<=int(budget)<=500 or not math.isfinite(step) or step<=0:raise ValueError('Budget 1–500 and positive step required.')
    s=copy.deepcopy(settings);s['step']=min(.5,float(s['step']));s['auto_upward_direction']=False
    e=core.Engine19(geo);rng=np.random.default_rng(seed);locks=locks or {};original=m.serial();best=None;best_r=None;near=None;near_rank=None;seen=set();failures={}
    def evaluate(p):
        nonlocal best,best_r,near,near_rank
        key=tuple(round(v,6) for k in m.p for v in p[k])
        if key in seen:return
        seen.add(key)
        try:
            candidate=core.Mechanism(m.mode,p);r=e.evaluate(candidate,s)
            if not core.full_range_feasible(r):
                failures['Motion/clearance'] = failures.get('Motion/clearance',0)+1
                b=r.get('best',{});rank=(float(b.get('safe',0)), -float(r.get('hits',0)), float(r.get('score19') or 0),-core.moving_link_length(candidate))
                if near_rank is None or rank>near_rank:near,near_rank=candidate,rank
                return
            length=core.moving_link_length(candidate)
            if best is None or (length,-r['score19']) < (core.moving_link_length(best),-best_r['score19']):best,best_r=candidate,r
        except (ValueError,ArithmeticError,TypeError,KeyError) as ex:
            reason=str(ex).split(':')[-1].strip();failures[reason]=failures.get(reason,0)+1
    evaluate(original)
    for i in range(int(budget)):
        if cancel is not None and cancel.is_set():break
        base=best or near or m;p=base.serial()
        if i%3==0 and not any(any(v) for v in locks.values()):
            factor=(.97,.94,.90)[(i//3)%3];anchor=None
            if (i//3)%2==0:
                try:
                    end=s['hi'] if s['hi']>0 else s['lo'];samples=core.scale_path_samples(base,end,count=15)
                    anchor=core.path_fit_scale_centre(base,samples)
                except (ValueError,KeyError,ArithmeticError):pass
            p=core.scale_mechanism_points(m.mode,p,factor,anchor)
        else:
            free=[(k,j) for k in m.p for j in range(2) if not locks.get(k,[False,False])[j]]
            if not free:break
            k,j=free[i%len(free)];p[k][j]+=float(rng.choice([-1,1]))*step*(1 if i<budget/2 else .5)
        evaluate(p);progress(i+1,int(budget))
    return best,best_r,failures,len(seen)


class ViewerV34(core.ViewerV32):
    def __init__(self,root,folder=None):
        self._compact_notes=[];self._show_notes=False;self._report={};self._library_repo=None;self._local_cancel=None;self._sync_busy=False;self._auto_job=None
        super().__init__(root,folder)
        root.title('Blue Sky Solar | TAB hinge V32.4 — collaboration')
        self.canvas.mpl_connect('scroll_event',self.scroll_zoom)
        menu=tk.Menu(root);project=tk.Menu(menu,tearoff=False);menu.add_cascade(label='Project',menu=project)
        for label,fn in [('Export project ZIP…',self.export_shared_project),('Import project ZIP…',self.import_shared_project),('Open project folder',lambda:self.open_folder(self.folder)),('Report a bug…',self.report_bug)]:project.add_command(label=label,command=fn)
        view=tk.Menu(menu,tearoff=False);menu.add_cascade(label='View',menu=view)
        view.add_command(label='Zoom out',command=lambda:self.zoom(1.5));view.add_command(label='Zoom in',command=lambda:self.zoom(1/1.5));view.add_command(label='Fit',command=self.fit);view.add_command(label='Toggle instructions',command=self.toggle_notes)
        tools=tk.Menu(menu,tearoff=False);menu.add_cascade(label='Tools',menu=tools);tools.add_command(label='Create shape…',command=self.create_shape);tools.add_command(label='Compact refinement…',command=self.start_compact);tools.add_command(label='Cancel compact refinement',command=self.cancel_compact)
        shared=tk.Menu(menu,tearoff=False);menu.add_cascade(label='Shared library',menu=shared)
        for label,fn in [('Choose GitHub clone…',self.choose_repo),('Pull designs',self.pull_designs),('Publish selected four-bar…',self.publish_design)]:shared.add_command(label=label,command=fn)
        self.auto_pull=tk.BooleanVar(value=False);self.auto_publish=tk.BooleanVar(value=False)
        shared.add_separator();shared.add_checkbutton(label='Auto-pull every 2 minutes',variable=self.auto_pull,command=self.toggle_auto_pull)
        shared.add_checkbutton(label='Auto-publish newly saved four-bars',variable=self.auto_publish,command=self.toggle_auto_publish)
        root.config(menu=menu)
        self.status.set('V32.4 | Project sharing, shapes, zoom and compact refinement in menu.')

    def note(self,parent,text):
        if len(text)<110 or isinstance(parent,tk.Toplevel):return super().note(parent,text)
        label=ttk.Label(parent,text=text,wraplength=445,justify='left');self._compact_notes.append((parent,label))
        if self._show_notes:label.pack(anchor='w',pady=3)

    def toggle_notes(self):
        self._show_notes=not self._show_notes
        for parent,label in self._compact_notes:
            if not label.winfo_exists():continue
            if not self._show_notes:label.pack_forget();continue
            siblings=parent.winfo_children();later=next((w for w in siblings[siblings.index(label)+1:] if w.winfo_manager()=='pack'),None)
            if later:label.pack(anchor='w',pady=3,before=later)
            else:label.pack(anchor='w',pady=3)

    def zoom(self,factor,x=None,y=None):
        self.ax.set_xlim(*zoom_limits(self.ax.get_xlim(),factor,x));self.ax.set_ylim(*zoom_limits(self.ax.get_ylim(),factor,y));self.canvas.draw_idle()
    def scroll_zoom(self,event):
        if event.inaxes is self.ax and not self.toolbar.mode:self.zoom(1.25 if event.button=='down' else .8,event.xdata,event.ydata)

    def export_shared_project(self):
        out=filedialog.asksaveasfilename(parent=self.root,defaultextension='.zip',filetypes=[('Project ZIP','*.zip')],initialfile='TAB_Hinge_Project.zip')
        if not out:return
        try:
            self.save_state();self.save_designs();report=self._report if self._report and messagebox.askyesno('Include bug report?','Include the current bug description and optional screenshot?',parent=self.root) else None
            export_project(self.folder,out,report);self.status.set('Project exported: '+out)
        except Exception as e:messagebox.showerror('Export failed',str(e),parent=self.root)

    def import_shared_project(self):
        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')]);
        if not archive:return
        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')
        if not parent:return
        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)
        if not name:return
        try:
            if Path(name).name!=name or name in ('.','..') or '\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')
            dest=import_project(archive,Path(parent)/name)
            subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)])
            self.status.set('Imported project opened separately: '+str(dest))
        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)

    def report_bug(self):
        w=tk.Toplevel(self.root);w.title('Report a bug');w.transient(self.root);w.geometry('510x360')
        ttk.Label(w,text='What happened? Include expected behaviour and steps to reproduce.').pack(anchor='w',padx=8,pady=6)
        text=tk.Text(w,height=10,wrap='word');text.pack(fill='both',expand=True,padx=8);image_path=tk.StringVar();ttk.Label(w,textvariable=image_path,wraplength=480).pack(anchor='w',padx=8)
        ttk.Button(w,text='Attach screenshot (optional)…',command=lambda:image_path.set(filedialog.askopenfilename(parent=w,filetypes=[('Images','*.png *.jpg *.jpeg *.webp')]))).pack(anchor='w',padx=8)
        def submit():
            try:
                desc=text.get('1.0','end').strip()
                if not desc:raise ValueError('Enter a description.')
                report={'bug_report.json':json_bytes({'version':VERSION,'timestamp':datetime.now().isoformat(),'description':desc})}
                if image_path.get():
                    from PIL import Image
                    from io import BytesIO
                    path=Path(image_path.get())
                    if path.stat().st_size>16*1024*1024:raise ValueError('Screenshot must be under 16 MB.')
                    with Image.open(path) as im:
                        if im.width*im.height>25_000_000:raise ValueError('Screenshot is too large.')
                        buf=BytesIO();im.convert('RGB').save(buf,format='PNG');report['bug_screenshot.png']=buf.getvalue()
                self._report=report;w.destroy();self.export_diagnostics()
            except Exception as e:messagebox.showerror('Bug report',str(e),parent=w)
        ttk.Button(w,text='Export diagnostic ZIP',command=submit).pack(pady=8)

    def export_diagnostics(self):
        base=self.folder/'TAB_Hinge_Diagnostics';before=set(base.glob('*.zip'));opener=self.open_folder
        self.open_folder=lambda p:None
        try:super().export_diagnostics()
        finally:self.open_folder=opener
        new=set(base.glob('*.zip'))-before
        if len(new)==1:
            path=new.pop()
            try:
                temp=path.with_suffix('.tmp')
                try:
                    with zipfile.ZipFile(path) as old,zipfile.ZipFile(temp,'w',zipfile.ZIP_DEFLATED) as z:
                        for item in old.infolist():
                            data=old.read(item.filename)
                            if item.filename=='diagnostic.json':
                                obj=json.loads(data);obj['version']=VERSION;obj['base_version']='V32.3';data=json.dumps(obj,indent=2).encode('utf-8')
                            z.writestr(item.filename,data)
                        z.write(Path(__file__),'TAB_Hinge_Viewer_V32_4.py')
                        for n,b in self._report.items():z.writestr(n,b)
                    os.replace(temp,path)
                finally:temp.unlink(missing_ok=True)
                self.status.set('Diagnostic ZIP (V32.4) saved: '+str(path));opener(base)
            except Exception as e:self.status.set('Diagnostic saved; report append failed: '+str(e))

    def create_shape(self):
        w=tk.Toplevel(self.root);w.title('Create collision shape');w.transient(self.root)
        vals={'Name':'Obstacle','Type':'Polygon (draw)','Checks':'All moving','Plane':'ALL','Y centre':'0','Z centre':'0','Width mm':'50','Height mm':'50'}
        fields={}
        for key,val in vals.items():
            f=ttk.Frame(w);f.pack(fill='x',padx=8,pady=2);ttk.Label(f,text=key,width=15).pack(side='left');v=tk.StringVar(value=val);fields[key]=v
            options={'Type':['Polygon (draw)','Rectangle','Ellipse'],'Checks':['All moving','TAB body','Links']}.get(key)
            (ttk.Combobox(f,textvariable=v,values=options,state='readonly') if options else ttk.Entry(f,textvariable=v)).pack(side='left')
        def submit():
            try:
                name=fields['Name'].get().strip();plane=core.plane_names(fields['Plane'].get());kind=fields['Type'].get()
                if not name or len(name)>80 or ' vs ' in name or any(r['name']==name for r in self.c19['regions']):raise ValueError('Choose a unique shape name without " vs ".')
                if ',' in plane:raise ValueError('Choose one plane or ALL.')
                rule=dict(name=name,plane=plane,role=fields['Checks'].get(),when='Motion',exclude=True)
                if kind=='Polygon (draw)':w.destroy();self.draw19(rule);return
                rule['points']=shape_points(kind,[float(fields['Y centre'].get()),float(fields['Z centre'].get())],fields['Width mm'].get(),fields['Height mm'].get(),self.c19)
                self.c19['regions'].append(rule);self.update_regions();self.show19.set(True);self.changed19();w.destroy()
            except Exception as e:messagebox.showerror('Create shape',str(e),parent=w)
        ttk.Button(w,text='Create',command=submit).pack(pady=8)

    def choose_repo(self):
        if self._sync_busy:return self.status.set('Finish the current sync first.')
        self.auto_publish.set(False);self.auto_pull.set(False);self.toggle_auto_pull()
        p=filedialog.askdirectory(parent=self.root,title='Select dedicated shared GitHub repository clone')
        if p:self._library_repo=Path(p);self.status.set('Shared library clone: '+p)

    def toggle_auto_pull(self):
        if self._auto_job is not None:self.root.after_cancel(self._auto_job);self._auto_job=None
        if not self.auto_pull.get():return
        if self._library_repo is None:
            self.choose_repo()
            if self._library_repo is None:return
            self.auto_pull.set(True)
        def tick():
            self._auto_job=None
            if not self.auto_pull.get():return
            if not self._sync_busy and self._opt is None and self._local_cancel is None and self._refine_cancel is None:self.pull_designs()
            self._auto_job=self.root.after(120000,tick)
        self._auto_job=self.root.after(120000,tick)

    def toggle_auto_publish(self):
        if not self.auto_publish.get():return
        if self._library_repo is None:
            self.choose_repo()
            if self._library_repo is None:return
        self.auto_publish.set(messagebox.askyesno('Enable auto-publish?','Every newly saved four-bar will be sent to the selected GitHub clone. Verify repository privacy and permission to share joint geometry. Existing designs are not sent.',parent=self.root))

    def add_design(self):
        count=len(self.designs);super().add_design()
        if not getattr(self,'auto_publish',None) or not self.auto_publish.get() or len(self.designs)<=count:return
        d=self.designs[-1]
        if d['mode']!='4-bar':return
        if self._sync_busy:return self.status.set('Saved locally; sync is busy. Publish this candidate manually.')
        try:rec=shared_record(d,self.geometry_hash)
        except Exception as e:return self.status.set('Saved locally; auto-publish skipped: '+str(e))
        self._sync(lambda repo:publish_library(repo,rec),lambda s:self.status.set(s))

    def _sync(self,fn,done):
        if self._sync_busy:return self.status.set('A library sync is already running.')
        if self._library_repo is None:self.choose_repo()
        if self._library_repo is None:return
        repo=self._library_repo;self._sync_busy=True;q=queue.Queue();self.status.set('Synchronizing library…')
        def worker():
            try:q.put((True,fn(repo)))
            except Exception as e:q.put((False,str(e)))
        def poll():
            try:ok,result=q.get_nowait()
            except queue.Empty:self.root.after(150,poll);return
            self._sync_busy=False
            try:
                if not ok:raise ValueError(result)
                done(result)
            except Exception as e:messagebox.showerror('Library sync',str(e),parent=self.root)
        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)

    def pull_designs(self):
        def done(value):
            records,errors=value
            def validate(d):self.validate_snapshot(d['geometry_snapshot']);core.validate_candidate_snapshot(self,core.Mechanism(d['mode'],d['points']),d,d['geometry_snapshot'])
            new,n,skipped=merge_shared(self.designs,records,self.geometry_hash,validate)
            if n:self.write_json(self.designfile,{'designs':new});self.designs=new;self.update_library()
            self.status.set(f'Library: {n} new designs; {len(errors)+len(skipped)} rejected. Rescan imported candidates.')
            if errors or skipped:messagebox.showwarning('Skipped designs','\n'.join((errors+skipped)[:8]),parent=self.root)
        self._sync(pull_library,done)

    def publish_design(self):
        i=self.chosen()
        if i is None:return self.status.set('Select a saved four-bar in Designs.')
        try:rec=shared_record(self.designs[i],self.geometry_hash)
        except Exception as e:return messagebox.showerror('Publish design',str(e),parent=self.root)
        if not messagebox.askyesno('Publish to shared repository','This shares joint coordinates, settings and classified geometry metadata. No CSV, reports or screenshots. Confirm your repository is private or you have permission to share.',parent=self.root):return
        self._sync(lambda repo:publish_library(repo,rec),lambda s:self.status.set(s))

    def start_compact(self):
        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Another optimization is active.')
        if not self.mechanism:return self.status.set('Load a mechanism first.')
        budget=simpledialog.askinteger('Compact refinement','Trial budget (each candidate receives a fine scan)',initialvalue=24,minvalue=1,maxvalue=500,parent=self.root)
        if budget is None:return
        try:
            settings=copy.deepcopy(self.settings());geo=self.collision_geometry();m=core.Mechanism(self.mechanism.mode,self.mechanism.serial());step=float(self.refine_step.get());sig=self.signature();locks=copy.deepcopy(self.c19.get('locks',{}));seed=int(self.c19.get('seed',42))
            if 'TAB' not in geo:raise ValueError('Classify TAB first.')
        except Exception as e:return messagebox.showerror('Refinement',str(e),parent=self.root)
        q=queue.Queue();cancel=threading.Event();self._local_cancel=cancel;self.stop_play()
        def worker():
            try:q.put(('done',compact_search(m,settings,geo,budget,step,seed,locks,cancel,lambda n,k:q.put(('progress',(n,k))))))
            except Exception as e:q.put(('error',str(e)))
        def poll():
            try:
                while True:
                    kind,result=q.get_nowait()
                    if kind=='progress':self.status.set(f'Compact search {result[0]}/{result[1]}');continue
                    self._local_cancel=None
                    if kind=='error':raise ValueError(result)
                    best,r,rejected,count=result
                    if cancel.is_set():return self.status.set('Compact search cancelled; mechanism unchanged.')
                    if self.signature()!=sig or self.settings()!=settings or self.mechanism is None or self.mechanism.serial()!=m.serial():return self.status.set('Project changed during search; result discarded.')
                    if best is None:return self.status.set(f'No feasible candidate in {count} evaluations: '+str(rejected)[:160])
                    old=core.moving_link_length(m);new=core.moving_link_length(best)
                    if new>=old-1e-6:return self.status.set(f'No shorter feasible design in {count} evaluations.')
                    if messagebox.askyesno('Compact candidate',f'Length {old:.1f} → {new:.1f} mm. Fine scan passed. Apply?',parent=self.root):
                        self.install_mechanism(best);self.save_state();self.status.set('Compact candidate applied; save as new design.')
                    return
            except queue.Empty:self.root.after(100,poll)
            except Exception as e:self._local_cancel=None;messagebox.showerror('Refinement',str(e),parent=self.root)
        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)

    def cancel_compact(self):
        if self._local_cancel:self._local_cancel.set();self.status.set('Cancelling after current scan…')
    def start_opt(self):
        if self._local_cancel is not None:return self.status.set('Cancel compact refinement first.')
        return super().start_opt()
    def refine(self):
        if self._local_cancel is not None:return self.status.set('Cancel compact refinement first.')
        return super().refine()
    def close_viewer(self):
        self.cancel_compact()
        if self._sync_busy and not messagebox.askyesno('Library sync running','Close while the sync is running? A local commit may need a manual push.',parent=self.root):return
        self.auto_pull.set(False);self.toggle_auto_pull()
        # Flush pending Matplotlib redraws before destroying the Tk root.
        try:self.root.update_idletasks()
        except tk.TclError:pass
        super().close_viewer()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args()
    root=tk.Tk()
    try:app=ViewerV34(root,args.project)
    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise
    root.mainloop()
