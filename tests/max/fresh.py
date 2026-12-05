import ctypes
import json
import math
import os
from pathlib import Path
import sys
import traceback
import pymxs
from pymxs import runtime as rt

out=Path(os.environ['CT_PROOF'])
report={}
def save(): (out/'result.json').write_text(json.dumps(report,indent=2,default=str),encoding='utf-8')
def stage(label):
    report['stage']=label
    save()
sys.path.insert(0,str(Path(__file__).resolve().parent))
from fixtures import matrix,diff,make_spline,make_vehicle,verify_loaded_plugin
def status():return lib.ctStatus()
def success(result):assert result>0, status()
try:
    stage('loading')
    dll=Path(os.environ['CT_INSTALLED'] if 'CT_INSTALLED' in os.environ else os.environ['CT_PLUGIN'])
    if 'CT_INSTALLED' not in os.environ:rt.loadDllsFromDir(str(dll.parent),dll.name)
    lib=ctypes.CDLL(str(dll))
    lib.ctStatus.restype=ctypes.c_wchar_p
    lib.ctCopy.argtypes=[ctypes.c_int,ctypes.c_int,ctypes.c_double]
    lib.ctTrace.argtypes=[ctypes.c_int]*3+[ctypes.c_uint]
    verify_loaded_plugin(lib,dll,report)
    report['plugin_files']=[p.name for p in dll.parent.iterdir()] if 'CT_INSTALLED' not in os.environ else [dll.name]
    report['registered']={x:str(getattr(rt,x).classID) for x in ('CityTraffic_Road','CityTraffic_Cross','Vehicle','BusStop','Parking','StopLine','Obstacle','SpeedLimiter','TrafficLight','CityTraffic2Matrix3Controller','OpenTraffic','CityTraffic2')}
    assert str(rt.OpenTraffic)=='OpenTraffic' and report['registered']['OpenTraffic']==report['registered']['CityTraffic2']
    report['utility_name']=str(rt.OpenTraffic)
    rt.units.SystemType=rt.Name('centimeters')
    rt.units.SystemScale=1
    rt.frameRate=25
    rt.animationRange=rt.interval(-20,200)
    rt.setCommandPanelTaskMode(rt.Name('utility'))
    assert rt.utilityPanel.openUtility(rt.OpenTraffic)
    stage('authoring splines and helpers')
    road=make_spline([(0,-8000,0),(0,0,0),(0,15000,0)])
    mod=rt.CityTraffic_Road()
    assert abs(mod.Strip_Width-420)<.01 and mod.Max_Speed==100 and list(mod.Enable)==[True,True,True]
    rt.addModifier(road,mod)
    mod.Strip_Width=360
    mod.Forward_Strip=2
    mod.Backward_Strip=0
    mod.Max_Speed=55
    mod.Enable=rt.Array(True,True,True)
    cross=make_spline([(-2000,11000,0),(2000,11000,0)])
    cm=rt.CityTraffic_Cross()
    assert cm.Left_Turn and cm.Right_Turn and cm.Max_Speed==100
    rt.addModifier(cross,cm)
    report['modifier_names']=[str(mod.name),str(cm.name)]
    assert report['modifier_names']==['OpenTraffic Road','OpenTraffic Cross'], report['modifier_names']
    cm.Left_Turn=False
    helpers={}
    for i,k in enumerate(('BusStop','Parking','StopLine','Obstacle','SpeedLimiter','TrafficLight')):
        n=getattr(rt,k)(name='Proof '+k,pos=rt.point3(5000,300*i,0))
        assert abs(n.Width-100)<.01 and abs(n.Length-100)<.01,(k,n.Width,n.Length)
        if k=='SpeedLimiter':assert n.speed==30
        if k=='TrafficLight':assert n.Period==48000 and list(n.Diagram)==[1]*24 and n.User_Input==100
        n.Width=360; n.Length=200
        helpers[k]=str(rt.getPropNames(n.baseObject))
    report['editable_helpers']=helpers
    floor=rt.Plane(name='Road surface',width=5000,length=28000,pos=rt.point3(0,3500,0))
    success(lib.ctSurface(int(floor.handle)))
    stage('vehicle setup')
    parts=make_vehicle(180,-5500,4)
    rest=[matrix(n,0) for n in parts]
    rt.select(rt.Array(*parts))
    success(lib.ctUtilityCommand(1001))
    success(lib.ctUtilityCommand(1004))
    car=rt.selection[0]
    assert str(rt.classOf(car.baseObject))=='Vehicle'
    assert car.Max_Speed==200 and car.Stop_Time==60
    car.Acceleration=3
    car.Max_Speed=48
    errors=[diff(matrix(n,0),m) for n,m in zip(parts,rest)]
    assert max(errors)<.05,errors
    stage('six wheels and copies')
    busparts=make_vehicle(540,-7200,6)
    rt.select(rt.Array(*busparts));success(lib.ctUtilityCommand(1002));success(lib.ctUtilityCommand(1004))
    bus=rt.selection[0]
    assert bus.Wheel_Count==3 and int(bus.type)==1
    assert bus.Max_Speed==100 and bus.Stop_Time==10
    rt.select(car)
    success(lib.ctUtilityCommand(1012))
    success(lib.ctUtilityCommand(1016))
    clone=rt.selection[0]
    assert abs(clone.pos.y-car.pos.y-(car.Lenght+rt.units.decodeValue('1m')))<.1,(clone.pos,car.pos)
    assert sum(1 for n in rt.objects if str(rt.classOf(n.controller))=='CityTraffic2Matrix3Controller')==17
    byhandle=[int(n.handle) for n in parts+busparts]
    carhandle=int(car.handle); body=parts[0]
    stage('trace1')
    success(lib.ctUtilityCommand(1025))
    success(lib.ctUtilityCommand(1026))
    success(lib.ctTrace(-20,180,2,7))
    def peak(n,start=-20):
        pos=[matrix(n,i)[3] for i in range(start,181)]
        return max(math.dist(a,b) for a,b in zip(pos,pos[1:]))*.01*25*3.6
    fast=peak(body)
    assert fast>12,fast
    assert math.dist(matrix(busparts[0],0)[3],matrix(busparts[0],140)[3])>200
    assert any(diff(matrix(n,31)[:3],matrix(n,46)[:3])>.1 for n in busparts[1:])
    report['peak_before_kmh']=fast
    stage('speed edit and retrace')
    car.Max_Speed=6
    success(lib.ctTrace(-20,180,2,7))
    slow=peak(body)
    steady=peak(body,45)
    report['steady_after_kmh']=steady
    assert 5.5<steady<6.05 and slow<6.25,(steady,slow)
    report['peak_after_kmh']=slow
    sig=rt.getNodeByName('Proof TrafficLight')
    sig.pos=rt.point3(180,-4800,0);sig.Width=300;sig.Length=80;sig.Input_Type=1;sig.User_Input=0
    success(lib.ctTrace(-20,180,2,7))
    red_y=matrix(body,180)[3][1]
    sig.User_Input=100
    success(lib.ctTrace(-20,180,2,7))
    green_y=matrix(body,180)[3][1]
    assert green_y-red_y>30,(red_y,green_y)
    report['red_green_end_y_cm']=[red_y,green_y]
    stage('road edit')
    road.pos=road.pos+rt.point3(700,0,0)
    success(lib.ctTrace(-20,180,2,7))
    assert 480<matrix(body,150)[3][0]<1000,matrix(body,150)
    report['edited_road_x_cm']=matrix(body,150)[3][0]
    stage('roundtrip')
    frames=[-20,-13.5,0,45.5,90,150,180]
    before=[[matrix(rt.maxOps.getNodeByHandle(h),f) for f in frames] for h in byhandle]
    saved=out/'Native traffic.max'
    assert rt.saveMaxFile(str(saved),quiet=True)
    assert rt.loadMaxFile(str(saved),quiet=True,useFileUnits=True)
    after=[[matrix(rt.maxOps.getNodeByHandle(h),f) for f in frames] for h in byhandle]
    delta=max(diff(a,b) for as_,bs_ in zip(before,after) for a,b in zip(as_,bs_))
    assert delta<.001,delta
    report['reopened_matrices']=len(frames)*len(byhandle);report['roundtrip_max_component_error']=delta
    stage('reset and undo')
    body=rt.maxOps.getNodeByHandle(byhandle[0]); end=matrix(body,180)
    success(lib.ctReset())
    assert diff(matrix(body,180),rest[0])<.05
    rt.execute('max undo')
    assert diff(matrix(body,180),end)<.05
    report['undo']=True
    report['native_rollup_actions']=['Set Up Car','Set Up Bus','Do Copy Up','Trace','Reset']
    stage('utility UI')
    try:
        rt.setCommandPanelTaskMode(rt.Name('utility'))
        report['utility_opened']=bool(rt.utilityPanel.openUtility(rt.OpenTraffic))
        children=rt.windows.getChildrenHWND(rt.Name('max'))
        report['utility_controls']=sorted({str(item[4]).strip() for item in children if str(item[4]).strip() in ('Vehicle Setup','Vehicle Copy','Simulation','Car','Bus','Truck','Set Up','Do Copy','Surface','Start time','End time','Trace','Reset')})
    except Exception as e: report['utility_error']=str(e)
    assert report.get('utility_opened') and set(('Set Up','Do Copy','Trace','Reset','Car','Bus','Truck')).issubset(report['utility_controls'])
    import ctypes.wintypes as wt
    mods=(wt.HMODULE*4096)();size=wt.DWORD()
    ps=ctypes.WinDLL('psapi');kernel=ctypes.WinDLL('kernel32')
    kernel.GetCurrentProcess.restype=wt.HANDLE
    ps.EnumProcessModules.argtypes=[wt.HANDLE,ctypes.POINTER(wt.HMODULE),wt.DWORD,ctypes.POINTER(wt.DWORD)]
    ps.EnumProcessModules.restype=wt.BOOL
    kernel.GetModuleFileNameW.argtypes=[wt.HMODULE,wt.LPWSTR,wt.DWORD]
    proc=kernel.GetCurrentProcess()
    assert ps.EnumProcessModules(proc,mods,ctypes.sizeof(mods),ctypes.byref(size))
    names=[]
    for h in mods[:size.value//ctypes.sizeof(wt.HMODULE)]:
        path=ctypes.create_unicode_buffer(2048)
        kernel.GetModuleFileNameW(wt.HMODULE(h),path,2048)
        names.append(path.value)
    report['traffic_modules']=[p for p in names if Path(p).suffix.lower()=='.dlo'
                               and Path(p).stem.lower().startswith(('opentraffic','citytraffic'))]
    assert len(report['traffic_modules'])==1
    stage('terrain and timed signal')
    sys.path.insert(0,str(Path(__file__).resolve().parent))
    import terrain
    report['surface_test']=terrain.run(lib,make_vehicle,make_spline,matrix)
    report['success']=True
    stage('complete')
except BaseException:
    report['error']=traceback.format_exc()
    save()
    raise
