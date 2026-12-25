#!/usr/bin/env python3
"""Read camera identities and advertised formats; never start a stream."""
import argparse,json


def assess(serial,usb,profiles,stream=None):
    c=stream or dict(color_width=1280,color_height=720,depth_width=848,depth_height=480,fps=30)
    required={('color',c['color_width'],c['color_height'],c['fps'],'bgr8'),('depth',c['depth_width'],c['depth_height'],c['fps'],'z16')}
    missing=sorted(required-set(map(tuple,profiles)))
    return dict(serial=serial,usb=usb,ready=not missing,missing_profiles=missing,
        error=None if not missing else '腕相机USB '+usb+' 不支持配置的采集组合：'+str(missing)+'；核对部署采集配置与设备支持格式',
        camera_stream_started=False,motion_commands_sent=False)


def main():
    p=argparse.ArgumentParser();p.add_argument('--serial',required=True);p.add_argument('--stream-profile');a=p.parse_args()
    from pathlib import Path
    stream=json.loads(Path(a.stream_profile).read_text())if a.stream_profile else None
    import urllib.request
    try:
        with urllib.request.urlopen('http://127.0.0.1:8766/api/status',timeout=.5)as response:live=json.load(response)
        if(live.get('serial')==a.serial and live.get('error')is None
            and live.get('frame_age_s')is not None and live['frame_age_s']<.5
            and stream is not None and all(live.get('stream',{}).get(k)==stream[k]for k in ('color_width','color_height','depth_width','depth_height','fps'))):
            print(json.dumps(dict(ready=True,serial=a.serial,usb=live.get('usb'),source='live_camera_service',camera_stream_started=False),ensure_ascii=False));return 0
    except (OSError,ValueError):pass
    import pyrealsense2 as rs
    for d in rs.context().query_devices():
        if d.get_info(rs.camera_info.serial_number)!=a.serial:continue
        profiles=[]
        for sensor in d.query_sensors():
            for profile in sensor.get_stream_profiles():
                if profile.stream_type()not in (rs.stream.color,rs.stream.depth):continue
                video=profile.as_video_stream_profile()
                profiles.append((str(profile.stream_type()).split('.')[-1],video.width(),video.height(),profile.fps(),str(profile.format()).split('.')[-1]))
        print(json.dumps(assess(a.serial,d.get_info(rs.camera_info.usb_type_descriptor),profiles,stream),ensure_ascii=False));return 0
    print(json.dumps(dict(ready=False,serial=a.serial,error='未枚举到指定腕相机；检查线缆、视频节点映射与相机序列号',camera_stream_started=False),ensure_ascii=False));return 0


if __name__=='__main__':raise SystemExit(main())
