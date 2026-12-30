"""Control the MG400 Vision Sorting Cell."""
from copy import deepcopy
from datetime import datetime
import json
from pathlib import Path
import queue
import runpy
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import cv2
from camera_tools import CameraWorker, ImagePanel, map_pixel, DEFAULTS
from lidar_monitor import DANGER, SAFE, UNKNOWN, WARNING, ZONES, LidarMonitor, Scan, require_zone, validate_zones
from mg400_core import RealRobot, Runner, MODES, ROLES, record_point, load_project, require_default_frames
from ui_widgets import ScrollableTab
from vision_core import (CONVEYOR_OUTPUTS, END_FOR, OUTPUT_LABELS, StopProgram, condition_result,
                         add_pick_place_route, new_config, validate_config, analyse, SignalPolicy, referenced_signals, execute_pass,
                         save_config, load_config, uses_lidar, STABLE_FRAMES)

HERE=Path(__file__).resolve().parent
ZONE_FILE = Path(__file__).with_name('zones.py')
APP_TITLE = 'MG400 Vision Sorting Cell'
FILE_STEM = 'mg400-vision-sorting-cell'
ZONE_COLOURS = {SAFE: '#d9efdf', WARNING: '#fff0bd', DANGER: '#f5cccc', UNKNOWN: '#e9edf0'}
ZONE_TARGET = 'LiDAR zone'
RUN_TARGET = 'Run requested'
CAMERA_PREFIX = 'Camera: '


class VisionPickApp:
    def __init__(self,root):
        self.root=root; self.config=new_config(); self.robot=None; self.camera=None
        self.frame=None; self.frozen=None; self.frame_id=0
        self.sample_xy=None
        self.camera_note='Camera stopped'
        self.lidar = None
        self.lidar_scan = Scan(UNKNOWN, 'Start LiDAR to read the live zones')
        self.lidar_guard = None
        self.snapshot_floor = 0
        self.monitoring=False; self.auto=False; self.busy=False; self.job=False; self.stopping=False
        self.closing=False; self.pause=False; self.runner=None; self.events=queue.Queue()
        self.policy=SignalPolicy(); self.results={}; self.draw_start=None; self.pending_rect=None
        self.passes=0; self.branches=0; self.generation=0; self.logging_error=''
        self.log_path=HERE/'logs'/(FILE_STEM+'-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.jsonl')
        root.title(APP_TITLE)
        root.geometry(f'{min(1180,root.winfo_screenwidth()-60)}x{min(820,root.winfo_screenheight()-110)}')
        root.minsize(760,500); root.columnconfigure(0,weight=1); root.rowconfigure(1,weight=1)
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.ip=tk.StringVar(value='192.168.1.6')
        self.camera_index=tk.StringVar(value='0'); self.verified=tk.BooleanVar(value=False)
        self.status=tk.StringVar(); self.notice=tk.StringVar(value='Connect the MG400. Start the USB camera for programs that use camera signals.')
        self.robot_mode_text = tk.StringVar(value='Robot disconnected')
        self.robot_frames_text = tk.StringVar(value='User Frame —  |  Tool Frame —')
        head=ttk.Frame(root,padding=6); head.grid(row=0,column=0,sticky='ew')
        top = ttk.Frame(head)
        top.pack(fill='x')
        robot_panel = ttk.Frame(top, padding=(12, 0, 0, 0))
        robot_panel.pack(side='right', anchor='n')
        ttk.Label(robot_panel, textvariable=self.robot_mode_text, anchor='e').pack(fill='x')
        self.robot_frames_label = ttk.Label(robot_panel, textvariable=self.robot_frames_text,
                                           anchor='e', foreground='#445469')
        self.robot_frames_label.pack(fill='x')
        controls = ttk.Frame(top)
        controls.pack(side='left', fill='x', expand=True)
        row=ttk.Frame(controls); row.pack(fill='x')
        ttk.Label(row,text='MG400 IP').pack(side='left')
        ttk.Entry(row,textvariable=self.ip,width=16).pack(side='left',padx=3)
        for text,fn in [('Connect',self.connect),('Disconnect',self.disconnect),('Enable servos',self.enable)]: self.button(row,text,fn).pack(side='left',padx=3)
        row=ttk.Frame(controls); row.pack(fill='x',pady=3)
        ttk.Label(row,text='Camera index').pack(side='left'); ttk.Entry(row,textvariable=self.camera_index,width=4).pack(side='left')
        self.button(row,'Start camera',self.start_camera).pack(side='left',padx=3)
        self.button(row,'Stop camera',self.stop_camera).pack(side='left',padx=3)
        ttk.Label(head,textvariable=self.status,foreground='#005c78').pack(anchor='w')
        self.tabs=ttk.Notebook(root); self.tabs.grid(row=1,column=0,sticky='nsew',padx=6)
        self.views={}
        for key,title in [('camera','Camera and signals'),('points','Teach points'),('program','Logic'),('run','Run'),('lidar','LiDAR zones')]:
            view=ScrollableTab(self.tabs); self.tabs.add(view,text=title); self.views[key]=view.content
        self.build_camera(); self.build_points(); self.build_program(); self.build_run(); self.build_lidar()
        self.global_bar=ttk.Frame(head,padding=(0,5,0,0)); self.global_bar.pack(fill='x')
        self.global_start=self.button(self.global_bar,'START PROGRAM',self.start); self.global_start.pack(side='left',padx=2)
        self.global_pause=self.button(self.global_bar,'Finish pass',self.pause_after); self.global_pause.pack(side='left',padx=2)
        self.global_stop=self.button(self.global_bar,'STOP PROGRAM',lambda:self.halt('Stopped by operator')); self.global_stop.pack(side='left',padx=2)
        self.global_live=self.button(self.global_bar,'Return to live',self.unfreeze); self.global_live.pack(side='left',padx=2)
        ttk.Checkbutton(head,text='I verified the station setup, starting position, motion paths, sensors used, and I/O polarity.',variable=self.verified).pack(anchor='w')
        self.overview_text=tk.StringVar()
        self.overview_label=ttk.Label(head,textvariable=self.overview_text,foreground='#005c78',wraplength=730)
        self.overview_label.pack(anchor='w')
        self.camera_warning=tk.StringVar(value='')
        self.camera_warning_label=ttk.Label(head,textvariable=self.camera_warning,foreground='#9a4200',wraplength=730)
        self.camera_warning_label.pack(anchor='w')
        self.global_detail=ttk.Label(head,textvariable=self.run_text,wraplength=730)
        self.global_detail.pack(anchor='w')
        footer=ttk.Frame(root,padding=6); footer.grid(row=2,column=0,sticky='ew'); footer.columnconfigure(0,weight=1)
        row=ttk.Frame(footer); row.grid(row=0,column=0,sticky='w')
        for text,fn in [('Save project',self.save),('Load project',self.load),('Export log',self.export_log)]: self.button(row,text,fn).pack(side='left',padx=2)
        self.button(footer,'STOP PROGRAM',lambda:self.halt('Stopped by operator')).grid(row=0,column=1)
        self.notice_label=ttk.Label(footer,textvariable=self.notice,wraplength=1050); self.notice_label.grid(row=1,column=0,columnspan=2,sticky='w')
        ttk.Label(footer,text='Application stop only; use the physical E-stop for emergencies. Faults do not deliberately release vacuum.').grid(row=2,column=0,columnspan=2,sticky='w')
        root.bind('<Configure>',self.resize_labels)
        self.refresh(); self.sync_global_controls(); self.after=root.after(80,self.tick)

    def resize_labels(self,event):
        if event.widget is self.root:
            for label in (self.notice_label,self.overview_label,self.global_detail,self.camera_warning_label):
                label.configure(wraplength=max(300,event.width-30))

    def sync_global_controls(self):
        self.global_start.configure(state='disabled' if self.auto or self.busy or self.job or self.stopping or self.closing else 'normal')
        self.global_pause.configure(state='normal' if self.auto or self.busy else 'disabled')
        self.global_live.configure(state='normal' if self.frozen is not None and not (self.auto or self.busy or self.job or self.stopping) else 'disabled')
        if self.stopping:
            program = 'STOPPING'
        elif self.pause:
            program = 'FINISHING pass'
        elif self.busy:
            program = 'RUNNING'
        elif self.auto:
            program = 'WAITING for signals' if self.camera_required() else 'READY for pass'
        else:
            program = 'STOPPED'
        if self.monitoring:
            index = self.camera.index if self.camera else self.camera_index.get()
            if self.frozen is not None:
                camera = 'FROZEN preview'
            elif self.frame is None:
                camera = f'Waiting for camera {index}...'
            elif self.camera_profile_warning():
                camera = f'LIVE camera {index} · preview only'
            else:
                camera = f'LIVE camera {index}'
        else:
            camera=self.camera_note
        lidar = self.lidar_scan.state if self.lidar_monitoring() else 'Off'
        self.overview_text.set(f'Program: {program} | Camera: {camera} | LiDAR: {lidar} | Passes: {self.passes} | Branches: {self.branches}')

    def button(self,parent,text,fn): return ttk.Button(parent,text=text,command=lambda:self.safe(fn))
    def combo(self,parent,var,values,width=24): return ttk.Combobox(parent,textvariable=var,values=values,width=width,state='readonly')
    def safe(self,fn):
        try: fn()
        except Exception as e: self.warn(str(e))
    def warn(self,text):
        self.notice.set(text); self.run_text.set('Warning: '+text)
        messagebox.showwarning(APP_TITLE,text,parent=self.root)
    def editable(self):
        if self.auto or self.busy or self.job or self.stopping or self.closing:
            raise ValueError('Finish or stop the current operation before editing.')
    def invalidate(self):
        self.verified.set(False); self.policy.reset()
    def log(self,text,**data):
        try:
            self.log_path.parent.mkdir(parents=True,exist_ok=True)
            with self.log_path.open('a',encoding='utf-8') as f: f.write(json.dumps(dict(time=datetime.now().astimezone().isoformat(),text=text,**data),allow_nan=False)+'\n')
        except OSError as e: self.logging_error=str(e)
    def background(self,fn,kind):
        self.editable(); self.job=True
        def work():
            try: self.events.put((kind,fn(),None))
            except Exception as e: self.events.put((kind,None,str(e)))
        threading.Thread(target=work,daemon=True).start()

    def build_camera(self):
        p=self.views['camera']
        ttk.Label(p,text='Each rectangle has its own RGB bounds and pixel threshold. Signals are software values, not physical DO outputs.').pack(anchor='w')
        row=ttk.Frame(p); row.pack(fill='x')
        self.live=ImagePanel(row,'Image: hover for pixel/RGB; drag on a frozen image to select an area'); self.live.pack(side='left',fill='both',expand=True)
        self.mask=ImagePanel(row,'Selected area RGB mask'); self.mask.pack(side='left',fill='both',expand=True)
        self.live.canvas.bind('<ButtonPress-1>',self.draw_begin); self.live.canvas.bind('<B1-Motion>',self.draw_move); self.live.canvas.bind('<ButtonRelease-1>',self.draw_end)
        for event in ('<Motion>','<ButtonPress-1>','<B1-Motion>'):
            self.live.canvas.bind(event,self.sample_event,add='+')
        self.sample_text=tk.StringVar(value='Hover over the image to read pixel (x, y) and RGB values.')
        ttk.Label(p,textvariable=self.sample_text,foreground='#005c78').pack(anchor='w',pady=3)
        row=ttk.Frame(p); row.pack(fill='x',pady=4)
        self.button(row,'Freeze for drawing',self.freeze).pack(side='left'); self.button(row,'Return to live',self.unfreeze).pack(side='left',padx=3)
        self.area_tree=ttk.Treeview(p,columns=('rect','count','threshold','signal'),show='tree headings',height=6)
        self.area_tree.heading('#0',text='Signal name'); self.area_tree.column('#0',width=130)
        for col in ('rect','count','threshold','signal'): self.area_tree.heading(col,text=col.title()); self.area_tree.column(col,width=135)
        self.area_tree.pack(fill='x'); self.area_tree.bind('<<TreeviewSelect>>',lambda e:self.select_area())
        row=ttk.Frame(p); row.pack(fill='x',pady=4)
        self.area_name=tk.StringVar(value='Area1'); self.minimum=tk.StringVar(value='100')
        ttk.Label(row,text='Signal name').pack(side='left'); ttk.Entry(row,textvariable=self.area_name,width=18).pack(side='left')
        ttk.Label(row,text='Minimum matching pixels').pack(side='left',padx=6); ttk.Entry(row,textvariable=self.minimum,width=8).pack(side='left')
        self.rgb={k:tk.StringVar(value=str(v)) for k,v in DEFAULTS.items()}
        row=ttk.Frame(p); row.pack(fill='x')
        for colour in 'rgb':
            ttk.Label(row,text=colour.upper()+' min / max').pack(side='left',padx=(8,2))
            for bound in ('min','max'): ttk.Entry(row,textvariable=self.rgb[colour+'_'+bound],width=5).pack(side='left')
        row=ttk.Frame(p); row.pack(fill='x',pady=5)
        for text,fn in [('Add drawn area',self.add_area),('Update selected',self.update_area),('Delete selected',self.delete_area)]: self.button(row,text,fn).pack(side='left',padx=3)
        ttk.Label(p,text=f'Overlapping areas are independent. Drawn bounds use original image pixels. A signal needs {STABLE_FRAMES} consecutive frames with the same result.').pack(anchor='w')

    def build_points(self):
        p=self.views['points']; row=ttk.Frame(p); row.pack(fill='x')
        self.point_name=tk.StringVar(value='Point1'); ttk.Entry(row,textvariable=self.point_name,width=22).pack(side='left')
        for text,fn in [('Record current TCP',self.record),('Delete selected',self.delete_point),('Import taught points',self.import_points),('New empty project',self.new_project)]: self.button(row,text,fn).pack(side='left',padx=3)
        self.point_tree=ttk.Treeview(p,columns=('pose','origin'),show='tree headings',height=10)
        self.point_tree.heading('#0',text='Name'); self.point_tree.heading('pose',text='X, Y, Z mm / R degrees'); self.point_tree.heading('origin',text='Origin')
        self.point_tree.pack(fill='x',pady=5)
        ttk.Label(p,text='Teach points with your own names for pickup, drop and approach movements. Plan a clear path from the current robot position.').pack(anchor='w',pady=5)
        row=ttk.Frame(p); row.pack(fill='x'); self.settings={}
        for key,label in [('speed','Speed % (1–20)'),('vacuum_on','DO1 active level'),('pressure_on','DO2 active level')]:
            self.settings[key]=tk.StringVar(); ttk.Label(row,text=label).pack(side='left',padx=4); ttk.Entry(row,textvariable=self.settings[key],width=5).pack(side='left')
        self.button(row,'Apply settings',self.apply_settings).pack(side='left')
        panel = ttk.LabelFrame(p, text='Conveyor output test', padding=6)
        panel.pack(fill='x', pady=8)
        for channel, label in CONVEYOR_OUTPUTS.items():
            row = ttk.Frame(panel)
            row.pack(fill='x')
            ttk.Label(row, text=label, width=34).pack(side='left')
            for level, state in ((0, 'Low'), (1, 'High')):
                self.button(row, state, lambda ch=channel, value=level: self.test_output(ch, value)).pack(side='left', padx=2)
        ttk.Label(panel, text='Use a test load first. Verify the signal levels and stop the belt before changing direction.').pack(anchor='w', pady=(4, 0))

    def build_program(self):
        p = self.views['program']
        self.logic_signals = tk.StringVar()
        ttk.Label(p, textvariable=self.logic_signals, foreground='#005c78', wraplength=680).pack(anchor='w', pady=4)
        row = ttk.Frame(p); row.pack(fill='x', pady=(0, 5))
        self.route_button = self.button(row, 'Add pick and place', self.pick_place_dialog)
        self.route_button.pack(side='left', padx=2)
        ttk.Label(row, text='Assign a camera signal to a pickup and a destination.').pack(side='left', padx=6)
        row=ttk.Frame(p); row.pack(fill='x')
        self.kind=tk.StringVar(value='If')
        actions = ('If', 'EndIf', 'MoveJ', 'MoveL', 'DO', 'Wait', 'Repeat', 'EndRepeat',
                   'While', 'EndWhile', 'Set speed', 'Stop program')
        self.action_combo=self.combo(row,self.kind,actions,13); self.action_combo.pack(side='left')
        self.target=tk.StringVar(); self.target_combo=self.combo(row,self.target,[],36); self.target_combo.pack(side='left',padx=3)
        self.value=tk.StringVar(value='1')
        self.value_label = tk.StringVar(value='Value')
        ttk.Label(row,textvariable=self.value_label).pack(side='left')
        self.value_combo = ttk.Combobox(row, textvariable=self.value, width=10)
        self.value_combo.pack(side='left', padx=3)
        self.kind.trace_add('write',lambda *a:self.action_fields())
        self.target.trace_add('write', lambda *_: self.value_fields())
        ttk.Label(p,text='If and While can read a camera signal or the LiDAR zone. Set speed uses a percentage of base speed.').pack(anchor='w',pady=4)
        row=ttk.Frame(p); row.pack(fill='x')
        for text,fn in [('Add',self.add_step),('Update selected',self.update_step),('Duplicate',self.duplicate_step),('Delete',self.delete_step),('Move up',lambda:self.reorder(-1)),('Move down',lambda:self.reorder(1)),('Check program',self.check_program)]: self.button(row,text,fn).pack(side='left',padx=2)
        self.program_tree=ttk.Treeview(p,columns=('action','details'),show='headings',height=16)
        self.program_tree.heading('action',text='Step / Action'); self.program_tree.column('action',width=250)
        self.program_tree.heading('details',text='Details'); self.program_tree.pack(fill='x',pady=5)
        self.program_tree.bind('<<TreeviewSelect>>',lambda e:self.select_step())
        ttk.Label(p,text='Add actions directly, or use If for conditions and Repeat or While to loop.').pack(anchor='w')

    def build_run(self):
        p=self.views['run']; self.run_text=tk.StringVar(value='Stopped. No robot motion on connection.')
        ttk.Label(p,textvariable=self.run_text,foreground='#005c78',wraplength=700,font=('Segoe UI',12,'bold')).pack(anchor='w',pady=8)
        ttk.Label(p,text='Use Start, Finish pass and Stop above the tabs. You can switch tabs during a run.').pack(anchor='w')
        self.snapshot_text=tk.StringVar(value='Snapshot: none'); ttk.Label(p,textvariable=self.snapshot_text).pack(anchor='w')
        self.count_text=tk.StringVar(value='Passes: 0 | completed IF branches: 0'); ttk.Label(p,textvariable=self.count_text).pack(anchor='w')
        self.run_signals=tk.StringVar(); ttk.Label(p,textvariable=self.run_signals,justify='left').pack(anchor='w',pady=6)
        ttk.Label(p,text='Start runs one pass. A While loop can repeat it. Camera conditions use a fresh snapshot in each pass.',wraplength=700).pack(anchor='w',pady=8)

    def build_lidar(self):
        panel = self.views['lidar']
        row = ttk.Frame(panel)
        row.pack(fill='x', pady=4)
        self.lidar_port = tk.StringVar()
        ttk.Label(row, text='RPLIDAR A1 serial port').pack(side='left')
        ttk.Entry(row, textvariable=self.lidar_port, width=14).pack(side='left', padx=4)
        self.button(row, 'Start LiDAR', self.start_lidar).pack(side='left', padx=2)
        self.button(row, 'Stop LiDAR', self.stop_lidar).pack(side='left', padx=2)
        self.lidar_status = ttk.Label(panel, text='Off · Start LiDAR to monitor zones', padding=6)
        self.lidar_status.pack(fill='x', pady=3)
        self.lidar_canvas = tk.Canvas(panel, width=630, height=430, highlightthickness=1,
                                     highlightbackground='#b7c5cc', background='white')
        self.lidar_canvas.pack(fill='x', pady=4)
        self.lidar_canvas.bind('<Configure>', lambda _event: self.draw_lidar())
        self.lidar_canvas.bind('<Map>', lambda _event: self.draw_lidar())
        legend = ttk.Frame(panel)
        legend.pack(fill='x')
        for state in ZONES:
            tk.Label(legend, text=state, background=ZONE_COLOURS[state], padx=8).pack(side='left', padx=(0, 5))
        ttk.Label(legend, text='Coordinates in metres · sensor at +').pack(side='left', padx=4)
        ttk.Label(panel, text='Set the station boundaries in zones.py, then start LiDAR to apply them.').pack(anchor='w', pady=5)

    def lidar_monitoring(self):
        return self.lidar is not None and not self.lidar.stop_event.is_set()

    def start_lidar(self):
        self.editable()
        if self.lidar and self.lidar.is_alive():
            raise ValueError('Stop LiDAR and wait for it to release the port before restarting.')
        port = self.lidar_port.get().strip()
        if not port:
            raise ValueError('Enter the LiDAR serial port, for example COM17.')
        zone_code = runpy.run_path(str(ZONE_FILE))
        define_zones = zone_code.get('define_zones')
        if not callable(define_zones):
            raise ValueError('Define the define_zones() function in zones.py.')
        boundaries = validate_zones(define_zones())
        self.lidar = LidarMonitor(port, boundaries)
        self.verified.set(False)
        self.lidar.start()
        self.log('LiDAR started', port=port, boundaries=boundaries)
        self.update_lidar()
        self.draw_lidar()

    def stop_lidar(self):
        if not self.lidar_monitoring():
            return
        self.lidar.stop_event.set()
        if self.lidar_guard is not None:
            self.halt('LiDAR stopped during the program.', force_disconnect=True)
        self.verified.set(False)
        self.update_lidar()

    def update_lidar(self):
        if self.lidar is None:
            return
        scan, _ = self.lidar.read()
        if self.lidar.stop_event.is_set():
            scan = Scan(UNKNOWN, 'LiDAR stopped')
        if scan == self.lidar_scan:
            return
        if scan.state != self.lidar_scan.state:
            self.log('LiDAR zone changed', zone=scan.state, detail=scan.detail, returns=len(scan.points))
        self.lidar_scan = scan
        detail = scan.detail or f'{len(scan.points)} valid returns'
        status = scan.state if self.lidar_monitoring() else 'Off'
        self.lidar_status.configure(text=f'{status} · {detail}', background=ZONE_COLOURS[scan.state])
        if self.lidar_canvas.winfo_ismapped():
            self.draw_lidar()

    def draw_lidar(self):
        canvas = self.lidar_canvas
        canvas.delete('all')
        width, height = canvas.winfo_width(), canvas.winfo_height()
        if min(width, height) <= 64:
            return
        boundaries = self.lidar.boundaries if self.lidar else ()
        extent = max(3.0, max((abs(v) * 1.15 for polygon in boundaries
                               for point in polygon for v in point), default=0.0))
        radius = (min(width, height) - 48) / 2
        centre_x, centre_y = width / 2, height / 2
        scale = radius / extent

        def locate(x, y):
            return centre_x + x * scale, centre_y - y * scale

        zone = self.lidar_scan.state
        canvas.create_rectangle(*locate(-extent, extent), *locate(extent, -extent),
                                fill=ZONE_COLOURS[SAFE if zone != UNKNOWN else UNKNOWN], outline='#b7c5cc')
        for boundary, state in zip(reversed(boundaries), (WARNING, DANGER)):
            vertices = [coordinate for point in boundary for coordinate in locate(*point)]
            canvas.create_polygon(*vertices, fill=ZONE_COLOURS[state], outline='#77665a', width=2)
        canvas.create_line(*locate(-extent, 0), *locate(extent, 0), fill='#81919b')
        canvas.create_line(*locate(0, -extent), *locate(0, extent), fill='#81919b')
        canvas.create_text(centre_x + radius + 10, centre_y, text='+x')
        canvas.create_text(centre_x, centre_y - radius - 10, text='+y')
        canvas.create_text(centre_x + radius, centre_y + radius + 10, text=f'{extent:g} m')
        for x, y in self.lidar_scan.points:
            if max(abs(x), abs(y)) <= extent:
                px, py = locate(x, y)
                canvas.create_oval(px-1.5, py-1.5, px+1.5, py+1.5, fill='#005c78', outline='')
        canvas.create_text(centre_x, centre_y, text='+', fill='#172b38', font=('Segoe UI', 14, 'bold'))

    def point_names(self): return {p['name']:p['id'] for p in self.config['robot']['points']}
    def refresh(self):
        self.point_tree.delete(*self.point_tree.get_children())
        for p in self.config['robot']['points']: self.point_tree.insert('', 'end',iid=p['id'],text=p['name'],values=(', '.join(f'{x:.2f}' for x in p['pose']),p['source']))
        for k,v in self.settings.items(): v.set(str(self.config['robot']['settings'][k]))
        self.area_tree.delete(*self.area_tree.get_children())
        for a in self.config['areas']: self.area_tree.insert('','end',iid=a['name'],text=a['name'],values=(str(a['rect']),'—',a['min_pixels'],'Unknown'))
        self.refresh_program(); self.action_fields(); self.display_signals()
    def refresh_program(self,select=None):
        self.program_tree.delete(*self.program_tree.get_children()); depth=0
        points={p['id']:p['name'] for p in self.config['robot']['points']}
        for i,s in enumerate(self.config['program']):
            kind=s['type']
            if kind in END_FOR.values(): depth=max(0,depth-1)
            detail = self.step_detail(s, points)
            self.program_tree.insert('','end',iid=str(i),values=(f'{i+1}. '+('    '*depth)+kind,detail))
            if kind in END_FOR: depth+=1
        if select is not None and 0<=select<len(self.config['program']): self.program_tree.selection_set(str(select)); self.program_tree.see(str(select))

    def step_detail(self, step, points):
        kind = step['type']
        if kind in ('If', 'While'):
            source = step.get('source', 'camera')
            if source == 'run':
                return RUN_TARGET
            target = ZONE_TARGET if source == 'zone' else step['signal']
            return f"{target} = {step['equals']}"
        if kind in ('MoveJ', 'MoveL'):
            return points.get(step['point'], '')
        if kind == 'DO':
            channel = step['channel']
            levels = ('Low', 'High') if channel in CONVEYOR_OUTPUTS else ('OFF', 'ON')
            return f"{OUTPUT_LABELS[channel]} = {levels[step['on']]}"
        if kind == 'Set speed':
            return f"{step['percent']}% of base speed"
        if kind == 'Wait':
            return f"{step['seconds']} s"
        return str(step.get('count', ''))

    def action_fields(self):
        if not hasattr(self,'target_combo'): return
        kind = self.kind.get()
        values = []
        if kind in ('If', 'While'):
            values = [CAMERA_PREFIX + area['name'] for area in self.config['areas']] + [ZONE_TARGET]
            if kind == 'While':
                values.insert(0, RUN_TARGET)
        elif kind in ('MoveJ', 'MoveL'):
            values = list(self.point_names())
        elif kind == 'DO':
            values = list(OUTPUT_LABELS.values())
        self.target_combo.configure(values=values)
        if self.target.get() not in values: self.target.set(values[0] if values else '')
        self.value_fields()

    def value_fields(self):
        kind, target = self.kind.get(), self.target.get()
        choices = ()
        entry = 'disabled'
        label = 'Value'
        if kind in ('If', 'While') and target != RUN_TARGET:
            choices = ZONES if target == ZONE_TARGET else ('0', '1')
        elif kind == 'DO':
            choices = ('Low', 'High') if target in CONVEYOR_OUTPUTS.values() else ('0', '1')
        elif kind in ('Wait', 'Repeat', 'Set speed'):
            entry = 'normal'
            label = {'Wait': 'Seconds', 'Repeat': 'Count', 'Set speed': 'Base speed %'}[kind]
        self.value_label.set(label)
        self.value_combo.configure(values=choices, state='readonly' if choices else entry)
        if choices and self.value.get() not in choices:
            self.value.set(choices[0] if target == ZONE_TARGET else choices[-1])

    def selected(self,tree):
        selection=tree.selection()
        if not selection: raise ValueError('Select a row first.')
        return selection[0]
    def select_area(self):
        if not self.area_tree.selection(): return
        a=next(a for a in self.config['areas'] if a['name']==self.area_tree.selection()[0])
        self.area_name.set(a['name']); self.minimum.set(str(a['min_pixels'])); self.pending_rect=None
        for k,v in self.rgb.items(): v.set(str(a['rgb'][k]))
    def candidate_area(self,rect):
        return dict(name=self.area_name.get().strip(),rect=rect,rgb={k:int(v.get()) for k,v in self.rgb.items()},min_pixels=int(self.minimum.get()))
    def add_area(self):
        self.editable()
        if warning := self.camera_profile_warning():
            raise ValueError(warning)
        if self.pending_rect is None: raise ValueError('Freeze an image and drag a rectangle first.')
        c=deepcopy(self.config); c['areas'].append(self.candidate_area(self.pending_rect))
        program=c['program']; c['program']=[]; validate_config(c); c['program']=program
        self.config=c; self.invalidate(); self.refresh(); self.pending_rect=None
        names = {area['name'] for area in c['areas']}
        next_name = next(f'Area{i}' for i in range(1, len(names)+2) if f'Area{i}' not in names)
        self.area_name.set(next_name)
        self.notice.set(f"Camera signal added: {c['areas'][-1]['name']}. Draw another area or use it in Logic.")
    def update_area(self):
        self.editable()
        if warning := self.camera_profile_warning():
            raise ValueError(warning)
        name=self.selected(self.area_tree); c=deepcopy(self.config)
        old=next(a for a in c['areas'] if a['name']==name); new=self.candidate_area(self.pending_rect or old['rect'])
        c['areas'][c['areas'].index(old)]=new
        for s in c['program']:
            if s.get('signal')==name: s['signal']=new['name']
        # Permit unfinished editor blocks while still validating the area.
        program=c['program']; c['program']=[]; validate_config(c); c['program']=program
        self.config=c; self.invalidate(); self.refresh(); self.pending_rect=None
    def delete_area(self):
        self.editable(); name=self.selected(self.area_tree)
        if any(s.get('signal')==name for s in self.config['program']): raise ValueError('Remove If or While references to this area before deleting it.')
        self.config['areas']=[a for a in self.config['areas'] if a['name']!=name]; self.invalidate(); self.refresh()
    def freeze(self):
        self.editable()
        if warning := self.camera_profile_warning():
            raise ValueError(warning)
        if self.frame is None: raise ValueError('No camera image received yet.')
        self.frozen=self.frame.copy(); self.pending_rect=None; self.invalidate(); self.notice.set('Drag a rectangle on the frozen image, then Add or Update. Return to live before starting.')
    def unfreeze(self):
        self.editable(); self.frozen=None; self.pending_rect=None; self.invalidate()
    def clear_sample(self):
        self.sample_xy=None
        self.live.canvas.delete('pixel-sample')
        self.sample_text.set('Hover over the image to read pixel (x, y) and RGB values.')
    def sample_source(self):
        if self.frozen is not None:
            return self.frozen
        return self.frame
    def sample_event(self,event):
        source=self.sample_source()
        if source is None or self.live.geometry is None:
            self.clear_sample(); return
        self.sample_xy=map_pixel(event.x,event.y,self.live.geometry,source.shape[1],source.shape[0])
        self.draw_sample()
    def draw_sample(self):
        canvas=self.live.canvas
        canvas.delete('pixel-sample')
        source=self.sample_source()
        if self.sample_xy is None or source is None or self.live.geometry is None:
            self.clear_sample(); return
        x,y=self.sample_xy
        h,w=source.shape[:2]
        if not (0<=x<w and 0<=y<h):
            self.clear_sample(); return
        # Read original BGR pixels, never the coloured outlines drawn for display.
        blue,green,red=(int(v) for v in source[y,x])
        state='FROZEN' if self.frozen is not None else 'LAST RECEIVED' if not self.monitoring else 'LIVE'
        label=f"{state} pixel ({x}, {y})\nRGB ({red}, {green}, {blue})"
        self.sample_text.set(label.replace('\n',' | '))
        left,top,width,height=self.live.geometry
        cx,cy=left+(x+.5)*width/w,top+(y+.5)*height/h
        for colour,thickness in (('black',4),('white',2)):
            canvas.create_line(cx-6,cy,cx+6,cy,fill=colour,width=thickness,tags='pixel-sample')
            canvas.create_line(cx,cy-6,cx,cy+6,fill=colour,width=thickness,tags='pixel-sample')
        text=canvas.create_text(left+8,top+8,text=label,anchor='nw',fill='white',font=('Segoe UI',10,'bold'),tags='pixel-sample')
        x0,y0,x1,y1=canvas.bbox(text)
        background=canvas.create_rectangle(x0-4,y0-3,x1+4,y1+3,fill='#152536',outline='white',tags='pixel-sample')
        canvas.tag_lower(background,text)
        canvas.create_rectangle(x1+10,y0,x1+28,y0+18,fill=f'#{red:02x}{green:02x}{blue:02x}',outline='white',tags='pixel-sample')
    def pixel(self,e):
        if self.frozen is None or self.live.geometry is None: return None
        return map_pixel(e.x,e.y,self.live.geometry,self.frozen.shape[1],self.frozen.shape[0])
    def draw_begin(self,e):
        if self.auto or self.busy: return
        self.draw_start=self.pixel(e)
    def draw_move(self,e):
        if self.draw_start and self.pixel(e):
            x,y=self.pixel(e); a,b=self.draw_start
            self.pending_rect=[min(a,x),min(b,y),max(a,x)+1,max(b,y)+1]
    def draw_end(self,e): self.draw_move(e); self.draw_start=None
    def record(self):
        self.editable()
        if not self.robot: raise ValueError('Connect a robot first.')
        name=self.point_name.get().strip()
        if name in self.point_names(): raise ValueError('Use a unique point name.')
        self.config['robot']['points'].append(record_point(name,self.robot.status())); self.invalidate(); self.refresh()
    def delete_point(self):
        self.editable(); point=self.selected(self.point_tree)
        if any(s.get('point')==point for s in self.config['program']): raise ValueError('Remove program references before deleting this point.')
        self.config['robot']['points']=[p for p in self.config['robot']['points'] if p['id']!=point]
        for row in self.config['robot']['assignments']:
            for k,v in row.items():
                if v==point: row[k]=''
        self.invalidate(); self.refresh()
    def import_points(self):
        self.editable(); path=filedialog.askopenfilename(parent=self.root,filetypes=[('MG400 points project','*.json')])
        if not path: return
        project=load_project(path)
        if any(point['source']!='real' for point in project['points']):
            raise ValueError('Import points recorded from the real MG400, not synthetic points.')
        if self.config['robot']['points'] and not messagebox.askyesno('Replace points?','Replace taught points and clear the conditional program?',parent=self.root): return
        project['program']=[]; self.config['robot']=project; self.config['program']=[]; self.invalidate(); self.refresh()
    def new_project(self):
        self.editable()
        if self.monitoring or self.camera: raise ValueError('Stop the camera and wait for it to close before creating a new project.')
        if not messagebox.askyesno('New project','Clear areas, taught points and the program? Save your current project first.',parent=self.root): return
        self.config=new_config(); self.frame=None; self.frozen=None
        self.clear_sample()
        self.results={}; self.pending_rect=None; self.passes=self.branches=0
        self.count_text.set('Passes: 0 | completed IF branches: 0'); self.snapshot_text.set('Snapshot: none')
        self.invalidate(); self.refresh(); self.notice.set('Empty project created. Connect the MG400 and build a program in Logic.')
    def apply_settings(self):
        self.editable(); c=deepcopy(self.config)
        for k,v in self.settings.items(): c['robot']['settings'][k]=int(v.get())
        program=c['program']; c['program']=[]; validate_config(c); c['program']=program
        self.config=c; self.invalidate()
    def make_step(self):
        kind=self.kind.get(); step={'type':kind}
        target, value = self.target.get(), self.value.get()
        if kind in ('If', 'While'):
            if target == RUN_TARGET:
                step['source'] = 'run'
            elif target == ZONE_TARGET:
                step.update(source='zone', equals=value)
            else:
                step.update(signal=target.removeprefix(CAMERA_PREFIX), equals=int(value))
        elif kind in ('MoveJ','MoveL'):
            if target not in self.point_names(): raise ValueError('Choose a taught point.')
            step['point']=self.point_names()[target]
        elif kind=='DO':
            channel = next(number for number, name in OUTPUT_LABELS.items() if name == target)
            level = ('Low', 'High').index(value) if channel in CONVEYOR_OUTPUTS else int(value)
            step.update(channel=channel, on=level)
        elif kind=='Wait': step['seconds']=float(value)
        elif kind=='Repeat': step['count']=int(value)
        elif kind=='Set speed': step['percent']=int(value)
        return step
    def add_step(self):
        self.editable(); self.config['program'].append(self.make_step()); self.invalidate(); self.refresh_program(len(self.config['program'])-1)

    def pick_place_dialog(self):
        self.editable()
        signals = [area['name'] for area in self.config['areas']]
        point_ids = self.point_names()
        if not signals:
            raise ValueError('Add a monitoring area on Camera and signals first.')
        if not point_ids:
            raise ValueError('Record pickup, placement, and approach points first.')

        dialog = tk.Toplevel(self.root)
        dialog.title('Add pick and place')
        dialog.transient(self.root)
        dialog.resizable(False, False)
        fields = ttk.Frame(dialog, padding=12)
        fields.pack(fill='both')
        signal = tk.StringVar(master=dialog, value=signals[0])
        ttk.Label(fields, text='Camera signal = 1').grid(row=0, column=0, sticky='w', padx=(0, 8))
        signal_select = self.combo(fields, signal, signals, width=30)
        signal_select.grid(row=0, column=1, sticky='ew', pady=3)

        points = {}
        labels = ('Pick approach', 'Pick position', 'Place approach', 'Place position')
        for index, (role, label) in enumerate(zip(ROLES, labels), 1):
            point = tk.StringVar(master=dialog)
            points[role] = point
            ttk.Label(fields, text=label).grid(row=index, column=0, sticky='w', padx=(0, 8))
            self.combo(fields, point, tuple(point_ids), width=30).grid(row=index, column=1, sticky='ew', pady=3)

        error = tk.StringVar(master=dialog)
        ttk.Label(fields, textvariable=error, foreground='#9a4200', wraplength=330).grid(
            row=5, column=0, columnspan=2, sticky='w')

        def add_route():
            try:
                self.editable()
                selected = {role: point_ids[field.get()] for role, field in points.items()
                            if field.get() in point_ids}
                first_row = add_pick_place_route(self.config, signal.get(), selected)
            except ValueError as exc:
                error.set(str(exc))
                return
            self.invalidate()
            self.refresh_program(first_row)
            self.notice.set(f"Added route for {signal.get()}: {points['pick'].get()} → {points['place'].get()}.")
            dialog.destroy()

        buttons = ttk.Frame(fields)
        buttons.grid(row=6, column=0, columnspan=2, sticky='e', pady=(6, 0))
        ttk.Button(buttons, text='Cancel', command=dialog.destroy).pack(side='left', padx=3)
        ttk.Button(buttons, text='Add to Logic', command=add_route).pack(side='left')
        dialog.bind('<Escape>', lambda _event: dialog.destroy())
        dialog.grab_set()
        signal_select.focus_set()

    def update_step(self):
        self.editable(); i=int(self.selected(self.program_tree)); self.config['program'][i]=self.make_step(); self.invalidate(); self.refresh_program(i)
    def duplicate_step(self):
        self.editable(); i=int(self.selected(self.program_tree)); self.config['program'].insert(i+1,deepcopy(self.config['program'][i])); self.invalidate(); self.refresh_program(i+1)
    def delete_step(self):
        self.editable(); i=int(self.selected(self.program_tree)); del self.config['program'][i]; self.invalidate(); self.refresh_program(min(i,len(self.config['program'])-1))
    def reorder(self,delta):
        self.editable(); i=int(self.selected(self.program_tree)); j=i+delta
        if 0<=j<len(self.config['program']): self.config['program'][i],self.config['program'][j]=self.config['program'][j],self.config['program'][i]; self.invalidate(); self.refresh_program(j)
    def select_step(self):
        if not self.program_tree.selection(): return
        s=self.config['program'][int(self.program_tree.selection()[0])]; self.kind.set(s['type']); self.action_fields()
        if s['type'] in ('If', 'While'):
            source = s.get('source', 'camera')
            if source == 'run':
                self.target.set(RUN_TARGET)
            else:
                self.target.set(ZONE_TARGET if source == 'zone' else CAMERA_PREFIX + s['signal'])
                self.value.set(str(s['equals']))
        elif s['type'] in ('MoveJ','MoveL'): self.target.set(next((p['name'] for p in self.config['robot']['points'] if p['id']==s['point']),''))
        elif s['type']=='DO':
            self.target.set(OUTPUT_LABELS[s['channel']])
            self.value.set(('Low', 'High')[s['on']] if s['channel'] in CONVEYOR_OUTPUTS else str(s['on']))
        elif s['type'] in ('Wait','Repeat'): self.value.set(str(s.get('seconds',s.get('count'))))
        elif s['type']=='Set speed': self.value.set(str(s['percent']))

    def check_program(self):
        validate_config(deepcopy(self.config),True)
        self.update_lidar()
        self.display_signals()
        zone = self.lidar_scan.state
        snapshot = self.current_camera_signals()
        conditions = [self.logic_signals.get()]
        if self.lidar_monitoring():
            conditions.append(f'Current LiDAR zone: {zone}')
        elif uses_lidar(self.config):
            conditions.append('Start LiDAR before running the zone conditions.')
        for index, step in enumerate(self.config['program'], 1):
            if step['type'] in ('If', 'While') and step.get('source') != 'run':
                _, _, matches = condition_result(step, snapshot, zone)
                result = 'Unknown' if matches is None else str(matches)
                conditions.append(f"Row {index}, {step['type']} {self.step_detail(step, {})}: {result}")
        details = '\n'.join(conditions)
        messagebox.showinfo('Program check', f'Program structure and references are valid.\n\n{details}',
                            parent=self.root)

    def connect(self):
        self.editable()
        if self.robot: raise ValueError('Disconnect the current robot first.')
        self.invalidate(); ip=self.ip.get().strip()
        self.background(lambda:RealRobot(ip),'connect')
    def disconnect(self):
        self.editable(); robot=self.robot; self.robot=None; self.invalidate()
        if robot: self.background(robot.close,'job')
    def enable(self):
        self.editable()
        robot = self.robot
        if robot is None:
            raise ValueError('Connect a robot first.')
        mode = robot.status()['mode']
        if mode == 5:
            self.notice.set('Robot is already enabled and idle.')
            return
        if mode == 6:
            raise ValueError('The robot is in Drag mode. Exit Drag using the robot teaching controls first.')
        if mode != 4:
            raise ValueError(f"Enable requires Disabled mode. The robot currently reports {MODES.get(mode, mode)}.")
        speed = self.config['robot']['settings']['speed']
        self.background(lambda: robot.enable(speed), 'job')

    def test_output(self, channel, level):
        self.editable()
        robot = self.robot
        if robot is None or robot.host != self.ip.get().strip() or robot.status()['mode'] != 5:
            raise ValueError('Connect to the selected MG400, enable servos and wait for idle.')
        if not self.verified.get():
            raise ValueError('Verify the station and I/O setup before testing an output.')

        def write():
            robot.output(channel, level)
            return channel, level

        self.background(write, 'output_test')

    def start_camera(self):
        self.editable()
        if self.monitoring or self.camera: raise ValueError('Stop the previous camera first.')
        index=int(self.camera_index.get())
        if not 0<=index<=99: raise ValueError('Camera index must be 0–99.')
        self.camera=CameraWorker(index); self.camera.start()
        self.opened_at=time.monotonic(); self.frame=None; self.frozen=None; self.monitoring=True; self.invalidate()
        self.clear_sample()
        self.camera_note=f'Opening camera {index}...'
        self.camera_warning.set('')
        self.live.clear(self.camera_note); self.mask.clear('Waiting for camera frames')
        self.sync_global_controls()
    def stop_camera(self):
        if self.camera_required():
            if self.auto or self.busy:
                self.halt('Camera stopped during a camera-dependent run.')
            self.verified.set(False)
        if self.camera: self.camera.stop_event.set()
        self.monitoring=False; self.frame=None; self.frozen=None; self.results={}; self.policy.reset()
        self.live.clear('Camera stopped'); self.mask.clear('Camera stopped')
        self.clear_sample()
        self.camera_warning.set('')
        self.camera_note='Camera stopped'; self.display_signals(); self.sync_global_controls()
    def require_camera_frame(self):
        if not self.monitoring or self.frame is None:
            raise ValueError('Start the camera and wait for a live frame.')

    def camera_required(self):
        return bool(referenced_signals(self.config))

    def captured_camera_profile(self):
        if self.frame is None or self.camera is None:
            return None
        height, width = self.frame.shape[:2]
        return dict(source='real', index=self.camera.index, size=[width, height])

    def camera_profile_warning(self):
        saved = self.config['camera']
        live = self.captured_camera_profile()
        if not self.config['areas'] or saved is None or live is None or live == saved:
            return ''
        saved_size = '×'.join(map(str, saved['size']))
        live_size = '×'.join(map(str, live['size']))
        return (f"Saved areas use camera {saved['index']} at {saved_size}. "
                f"The live preview uses camera {live['index']} at {live_size}. "
                "Camera signals need the saved camera profile.")

    def check_run_conditions(self):
        validate_config(deepcopy(self.config),True)
        if self.camera_required():
            self.require_camera_frame()
            if self.frozen is not None:
                raise ValueError('Return to live camera view before starting.')
            if warning := self.camera_profile_warning():
                raise ValueError(warning)
            if self.config['camera']['index'] != int(self.camera_index.get()):
                raise ValueError('Stop the camera and start the index configured for the image areas.')
        if not self.robot: raise ValueError('Robot disconnected. Click Connect, then verify setup before running.')
        if not self.verified.get(): raise ValueError('Confirm station setup, motion paths, sensors used, and I/O polarity.')
        if self.logging_error: raise ValueError('Evidence logging failed: '+self.logging_error)
        if self.robot.source!='real': raise ValueError('Connect the real MG400.')
        if self.robot.host!=self.ip.get().strip(): raise ValueError('Connected robot differs from selected IP.')
        status=self.robot.status()
        if not 0<=time.monotonic()-status['stamp']<=1: raise ValueError('Robot feedback is stale.')
        require_default_frames(status['frame'])
        if status['mode']!=5: raise ValueError('Cannot run in '+MODES.get(status['mode'],str(status['mode']))+'. Exit Drag and enable the robot; wait for idle.')
        used={s['point'] for s in self.config['program'] if 'point' in s}
        for p in self.config['robot']['points']:
            if p['id'] in used: self.robot.check_point(p)
        return status
    def start(self):
        self.editable()
        uses_camera = self.camera_required()
        if uses_camera and self.frozen is not None:
            self.require_camera_frame()
            if self.pending_rect is not None:
                raise ValueError('Add or update your drawn area, or click Return to live to discard the drawing, before starting.')
            self.frozen=None; self.policy.reset()
            self.notice.set('Preview returned to live camera. Waiting for fresh stable signals.')
        self.check_run_conditions()
        guard = None
        if self.lidar_monitoring():
            monitor = self.lidar
            _, interruption = monitor.read()

            def guard():
                return require_zone(monitor, interruption)

        elif uses_lidar(self.config):
            raise ValueError('This program uses a LiDAR zone. Set the boundaries in zones.py and start LiDAR.')
        zone = guard() if guard is not None else None
        self.log('program started', configuration=self.config, zone=zone, lidar_monitoring=guard is not None)
        if self.logging_error:
            raise ValueError('Cannot record the run: '+self.logging_error)
        self.lidar_guard = guard
        self.runner = Runner(self.robot, self.config['robot'])
        self.snapshot_floor = self.frame_id
        self.policy.reset(); self.auto=True; self.pause=False
        self.run_text.set('Waiting for fresh stable camera signals.' if uses_camera else 'Program ready.')
        self.sync_global_controls()

    def finish(self, reason):
        self.auto = False
        self.pause = False
        self.runner = None
        self.lidar_guard = None
        self.run_text.set(reason)
        self.log('program ended', reason=reason)

    def pause_after(self):
        if self.busy:
            self.pause=True; self.run_text.set('Finishing the current pass.')
        elif self.auto:
            self.finish('Stopped before the next pass.')
        self.sync_global_controls()

    def launch_pass(self,snapshot):
        self.check_run_conditions()
        config, runner, guard = deepcopy(self.config), self.runner, self.lidar_guard
        zone = guard() if guard is not None else None
        first = config['program'][0]
        if first['type'] == 'While':
            label, value, match = condition_result(first, snapshot, zone)
            self.log('while condition', condition=first, source=label, value=value, match=match)
            if not match:
                self.finish(f'While ended: {label} is {value}.')
                return
        counts = {name: result['count'] for name, result in self.results.items()} if snapshot else {}
        self.log('pass snapshot', snapshot=snapshot, counts=counts, zone=zone,
                 frame_id=self.frame_id if snapshot else None)
        if self.logging_error: raise ValueError('Cannot record the pass: '+self.logging_error)
        self.busy=True; self.policy.reset()
        camera = 'Snapshot: '+json.dumps(snapshot) if snapshot else 'Camera signals: unused'
        self.snapshot_text.set(f'{camera} | LiDAR at start: {zone or "Off"}')
        self.run_text.set('Running pass')
        generation=self.generation
        def notify(event): self.events.put(('progress',(generation,event),None))
        def work():
            try:
                lidar_checks = {'zone': guard, 'guard': guard} if guard is not None else {}
                count=execute_pass(config,snapshot,runner,notify,**lidar_checks)
                self.events.put(('pass',(generation,count),None))
            except StopProgram as end:
                self.events.put(('program_end', (generation, str(end)), None))
            except Exception as e: self.events.put(('pass',(generation,0),str(e)))
        threading.Thread(target=work,daemon=True).start()

    def halt(self,reason,force_disconnect=False):
        active=self.busy; self.auto=False; self.pause=False; self.policy.reset(); self.generation+=1
        self.run_text.set(reason); self.notice.set(reason); self.log('stopped',reason=reason)
        if self.runner: self.runner.cancel.set()
        self.runner = None
        self.lidar_guard = None
        if (active or force_disconnect) and self.robot is not None and not self.stopping:
            self.stopping=True; robot=self.robot
            self.robot=None; self.verified.set(False)
            self.notice.set(reason+' Reconnect the robot before running again.')
            def stop():
                error=None
                try: robot.stop()
                except Exception as e: error=str(e)
                finally:
                    try: robot.close()
                    except Exception as e: error=error or str(e)
                    self.events.put(('stop',None,error))
            threading.Thread(target=stop,daemon=True).start()
        self.sync_global_controls()
    def save(self):
        self.editable(); validate_config(deepcopy(self.config))
        path=filedialog.asksaveasfilename(parent=self.root,defaultextension='.json',initialfile=f'{FILE_STEM}.json')
        if path: save_config(path,self.config); self.notice.set('Project saved.')
    def load(self):
        self.editable()
        if self.monitoring or self.camera: raise ValueError('Stop the camera before loading another project.')
        path=filedialog.askopenfilename(parent=self.root,filetypes=[(f'{APP_TITLE} project','*.json')])
        if path:
            self.config=load_config(path); self.frame=None; self.frozen=None
            self.clear_sample()
            self.camera_index.set(str(self.config['camera']['index']) if self.config['camera'] else '0')
            self.invalidate(); self.refresh(); self.notice.set('Project loaded. Connect the sensors used in Logic and verify the station before starting.')
    def export_log(self):
        path=filedialog.asksaveasfilename(parent=self.root,defaultextension='.jsonl',initialfile=f'{FILE_STEM}-log.jsonl')
        if path:
            if not self.log_path.exists(): raise ValueError('No session log yet.')
            Path(path).write_bytes(self.log_path.read_bytes())
    def process_events(self):
        while True:
            try: kind,data,error=self.events.get_nowait()
            except queue.Empty: break
            if kind in ('connect','job','output_test'):
                self.job=False
                if kind=='connect' and not error: self.robot=data
                if error: self.warn(error)
                elif kind == 'output_test':
                    channel, level = data
                    self.notice.set(f"{CONVEYOR_OUTPUTS[channel]} readback: {('Low', 'High')[level]}.")
                    self.log('manual conveyor output confirmed', channel=channel, level=level)
            elif kind=='stop':
                self.stopping=False
                if error: self.warn('Robot stop failed: '+error)
            elif kind=='progress':
                generation,event=data
                if generation!=self.generation: continue
                if event['kind']=='condition':
                    result = 'UNKNOWN' if event['match'] is None else str(event['match']).upper()
                    text=f"Row {event['row']+1}: IF {event['signal']} ({event['value']}) → {result}"
                elif event['kind']=='output':
                    text = f"Row {event['row']+1}: DO{event['channel']} readback {('Low', 'High')[event['level']]}."
                else:
                    action=event['action']
                    target=next((p for p in self.config['robot']['points'] if p['id']==action.get('point')),None)
                    if target:
                        pose=', '.join(f'{v:.2f}' for v in target['pose'])
                        text=f"Row {event['row']+1}: {action['type']} to {target['name']} ({pose}) at {event['speed']}% controller speed."
                    else:
                        detail = self.step_detail(action, {})
                        text=f"Row {event['row']+1}: {action['type']} {detail}".rstrip()
                self.run_text.set(text); self.log('execution',event=event)
            elif kind == 'program_end':
                generation, reason = data
                self.busy = False
                if generation == self.generation:
                    self.finish(reason)
            elif kind=='pass':
                generation,count=data; self.busy=False; self.policy.reset()
                self.snapshot_floor = self.frame_id
                if generation!=self.generation: continue
                if error:
                    self.halt('Execution failed: '+error,force_disconnect=True)
                    self.warn(error)
                else:
                    self.passes+=1; self.branches+=count; self.log('pass completed',branches=count)
                    self.count_text.set(f'Passes: {self.passes} | completed IF branches: {self.branches}')
                    if self.pause or self.config['program'][0]['type'] != 'While':
                        self.finish('Pass completed.')
                    else:
                        self.run_text.set('Pass completed. Waiting for the next While check.')
    def camera_failed(self,error):
        # A failed capture invalidates control observations, not the preview image.
        self.monitoring=False; self.policy.reset()
        if self.camera: self.camera.stop_event.set()
        self.camera_note='Camera error: '+str(error)
        self.camera_warning.set(self.camera_note+(' Showing the last received image.' if self.frame is not None else ' No image received.')+' Restart the camera.')
        if (self.auto or self.busy) and self.camera_required():
            self.halt(str(error)); self.warn(str(error))
        else: self.notice.set(str(error))
        self.draw_sample()
        self.display_signals()

    def update_camera(self):
        if not self.monitoring: return
        try:
            if self.camera:
                try: packet=self.camera.messages.get_nowait()
                except queue.Empty: packet=None
                if packet:
                    if packet[0]=='error': raise ConnectionError(packet[1])
                    _,self.frame,self.frame_id=packet
                elif not self.camera.is_alive():
                    raise ConnectionError('Camera stopped sending frames. Restart the camera.')
            if self.frame is None:
                age=max(0,time.monotonic()-self.opened_at)
                self.camera_warning.set(f'Waiting for camera {self.camera_index.get()}: no image received ({age:.1f} s).')
                return
            profile = self.captured_camera_profile()
            if not self.config['areas'] and self.config['camera'] != profile:
                self.config['camera'] = profile
                self.frozen = self.pending_rect = None
                self.policy.reset()
            mismatch = self.camera_profile_warning()
            if mismatch:
                self.results = {}
                self.policy.reset()
                self.frozen = self.pending_rect = None
                self.camera_warning.set(mismatch)
                if (self.auto or (self.busy and not self.stopping)) and self.camera_required():
                    self.halt(mismatch); self.warn(mismatch)
            else:
                self.camera_warning.set('')
                self.results = analyse(self.frame, self.config)
                if self.frozen is None and (not self.auto or self.busy or self.frame_id > self.snapshot_floor):
                    self.policy.observe(self.results,self.frame_id)
            self.render()
        except Exception as error:
            self.camera_failed(error)

    def show_robot_feedback(self, feedback):
        if feedback is None:
            self.robot_mode_text.set('Robot disconnected' if self.robot is None else 'Robot feedback unavailable')
            self.robot_frames_text.set('User Frame —  |  Tool Frame —')
            self.robot_frames_label.configure(foreground='#445469')
            self.status.set('')
            return

        mode = feedback['mode']
        frame = feedback['frame']
        user, tool = frame['user'], frame['tool']
        self.robot_mode_text.set(MODES.get(mode, f'Robot mode {mode}'))
        self.robot_frames_text.set(f'User Frame {user}  |  Tool Frame {tool}')
        self.robot_frames_label.configure(foreground='#005c78' if (user, tool) == (0, 0) else '#9a4200')
        pose = ', '.join(f'{value:.2f}' for value in feedback['pose'])
        self.status.set(f"{feedback['source'].upper()} {feedback['host']} | TCP: {pose} | DI: {feedback['di']} DO: {feedback['do']}")

    def tick(self):
        try:
            if self.auto and self.lidar_guard is not None:
                try:
                    self.lidar_guard()
                except RuntimeError as error:
                    self.halt(str(error), force_disconnect=True)
                    self.warn(str(error))
            self.process_events()
            self.update_lidar()
            if self.camera and not self.camera.is_alive() and not self.monitoring: self.camera=None
            self.update_camera()
            status = None
            try:
                if self.robot is not None:
                    status = self.robot.status()
            finally:
                self.show_robot_feedback(status)
            if status is not None and self.auto and (not 0<=time.monotonic()-status['stamp']<=1 or status['mode'] not in ((5,7) if self.busy else (5,))):
                raise RuntimeError('Robot state changed: '+MODES.get(status['mode'],str(status['mode'])))
            if self.auto and not self.busy and not self.stopping:
                signals = referenced_signals(self.config)
                try: snapshot=self.policy.snapshot(signals) if signals else {}
                except ValueError as e: self.run_text.set(str(e))
                else: self.launch_pass(snapshot)
        except Exception as e:
            if self.auto or self.busy:
                self.halt(str(e)); self.warn(str(e))
            else: self.notice.set(str(e))
            self.policy.reset(); self.results={}; self.display_signals()
        self.sync_global_controls()
        if self.closing:
            if not self.busy and not self.stopping and not self.job:
                if not any(worker and worker.is_alive() for worker in (self.camera, self.lidar)):
                    if self.robot: self.robot.close()
                    self.root.destroy(); return
        self.after=self.root.after(80,self.tick)
    def current_camera_signals(self):
        live = self.monitoring and self.frozen is None and self.policy.frame_id is not None
        return {area['name']: self.policy.signals.get(area['name']) if live else None
                for area in self.config['areas']}

    def display_signals(self):
        lines, summary = [], []
        signals = self.current_camera_signals()
        for area in self.config['areas']:
            name, threshold = area['name'], area['min_pixels']
            result = self.results.get(name)
            signal = signals[name]
            value = 'Unknown' if signal is None else str(signal)
            count = result['count'] if result else '—'
            if self.area_tree.exists(name):
                self.area_tree.item(name, values=(str(area['rect']), count, threshold, value))
            lines.append(f'{name}: {value} | matching pixels {count} / minimum {threshold}')
            summary.append(f'{name} = {value}')
        self.run_signals.set('\n'.join(lines))
        self.logic_signals.set('Camera signals: ' + ('  |  '.join(summary) if summary else 'Add a monitoring area'))
    def render(self):
        picture=(self.frozen if self.frozen is not None else self.frame).copy()
        mismatch = self.camera_profile_warning()
        if not mismatch:
            for a in self.config['areas']:
                x0,y0,x1,y1=a['rect']; signal=self.policy.signals.get(a['name']); colour=(40,160,40) if signal==1 else (0,130,240)
                cv2.rectangle(picture,(x0,y0),(x1-1,y1-1),colour,2); cv2.putText(picture,a['name'],(x0,max(15,y0-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,colour,1)
        if self.pending_rect:
            x0,y0,x1,y1=self.pending_rect; cv2.rectangle(picture,(x0,y0),(x1-1,y1-1),(255,100,0),2)
        self.live.show(cv2.cvtColor(picture,cv2.COLOR_BGR2RGB))
        self.draw_sample()
        selection=self.area_tree.selection(); name=selection[0] if selection else next(iter(self.results),None)
        if name in self.results: self.mask.show(self.results[name]['mask'])
        elif mismatch: self.mask.clear('Saved camera profile required for signals')
        else: self.mask.clear('Draw and add an area')
        self.display_signals()
    def close(self):
        self.closing=True; self.halt('Closing application'); self.monitoring=False
        if self.camera: self.camera.stop_event.set()
        if self.lidar: self.lidar.stop_event.set()


def main():
    root=tk.Tk(); VisionPickApp(root)
    root.mainloop()


if __name__=='__main__': main()
