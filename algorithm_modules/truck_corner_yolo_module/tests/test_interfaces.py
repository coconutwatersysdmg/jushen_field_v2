import tempfile
from pathlib import Path
from types import SimpleNamespace as S
import unittest
from algorithm_modules.truck_corner_yolo_module import extract_pose_detections,GuidedCornerWorkflow,build_capture_plan

class Boxes:
    xyxy=[[10.,20.,90.,100.]];conf=[.9];cls=[0.]
    def __len__(self):return len(self.conf)

def prediction(point=(12.25,27.5,.8)):
    return S(boxes=Boxes(),keypoints=S(data=[[list(point)]]),orig_shape=(120,200),names={0:'point'})

def radar():
    return dict(success=True,coordinate_frame='world',coordinate_unit='mm',
        corner_ids=['P1','P2','P3','P4'],world_points={f'P{i}':[1000*i,2000,1200] for i in range(1,5)})

class FakeDetector:
    def __init__(self,events=None):self.events=events if events is not None else []
    def predict(self,path):
        self.events.append('predict')
        return dict(success=True,detections=[dict(x=12.25,y=27.5,pixel_xy=[12.25,27.5])])

class Tests(unittest.TestCase):
    def test_uses_keypoint_not_box_centre(self):
        d=extract_pose_detections(prediction(),'sample.jpg')[0]
        self.assertEqual(d['pixel_xy'],[12.25,27.5]);self.assertNotEqual(d['pixel_xy'],[50.,60.])
        self.assertEqual(d['image_size_px'],[200,120])

    def test_rejects_missing_low_confidence_and_out_of_image_points(self):
        r=prediction();r.keypoints=None
        with self.assertRaises(ValueError):extract_pose_detections(r,'x.jpg')
        self.assertEqual(extract_pose_detections(prediction((12,27,.01)),'x.jpg'),[])
        self.assertEqual(extract_pose_detections(prediction((200,27,.8)),'x.jpg'),[])

    def test_failed_or_untransformed_radar_does_not_produce_motion_targets(self):
        for change in ({'success':False},{'coordinate_frame':'radar'},{'coordinate_unit':'m'},
            {'world_points':{'P1':[1,2,3]}},{'geometry_status':'partial'}):
            r=radar();r.update(change)
            with self.assertRaises(ValueError):build_capture_plan(r)
        p=build_capture_plan(radar())
        self.assertFalse(p['is_robot_motion_command'])
        self.assertEqual(p['capture_sequence'][0]['world_xyz_mm'],[1000.,2000.,1200.])

    def test_no_prediction_before_successful_current_capture(self):
        detector=FakeDetector();flow=GuidedCornerWorkflow(detector);plan=flow.prepare(radar())
        with tempfile.TemporaryDirectory() as directory:
            image=Path(directory)/'P1.jpg';image.write_bytes(b'test')
            valid=dict(success=True,plan_id=plan['plan_id'],point_id='P1',image_path=str(image))
            for change in ({'success':False},{'plan_id':'stale'},{'point_id':'P2'},{'image_path':str(image)+'.missing'}):
                capture=dict(valid,**change)
                with self.assertRaises(ValueError):flow.recognize_capture(plan,'P1',capture)
            self.assertEqual(detector.events,[])
            r=flow.recognize_capture(plan,'P1',valid)
            self.assertTrue(r['success']);self.assertIsNone(r['camera_world_xyz_mm']);self.assertFalse(r['final_world_ready'])

    def test_lidar_capture_predict_order_and_unique_photo_binding(self):
        events=[];flow=GuidedCornerWorkflow(FakeDetector(events))
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            def lidar(path):events.append('lidar');return radar()
            def capture(target):
                events.append('capture');image=root/(target['point_id']+'.jpg');image.write_bytes(b'test')
                return dict(success=True,plan_id=target['plan_id'],point_id=target['point_id'],image_path=str(image))
            result=flow.run('a.pcd',lidar,capture,root/'result')
            self.assertTrue(result['success']);self.assertEqual(events,['lidar']+['capture','predict']*4)
            self.assertEqual(result['camera_world_points'],{})
            plan=flow.prepare(radar());image=root/'shared.jpg';image.write_bytes(b'test')
            captures={pid:dict(success=True,plan_id=plan['plan_id'],point_id=pid,image_path=str(image)) for pid in plan['corner_ids']}
            with self.assertRaises(ValueError):flow.recognize_captures(plan,captures)

if __name__=='__main__':unittest.main()
