"""Demo output lifetime and cooperative cancellation; no actual model loading."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
import numpy as np


class DemoRuntimeTests(unittest.TestCase):
    def test_service_does_not_wrap_demo_preemption_as_an_algorithm_failure(self):
        from services.lidar_runtime import DemoPreempted
        from services.point_cloud_processing_service import PointCloudProcessingService
        with TemporaryDirectory() as folder:
            source=Path(folder)/'input.pcd';source.write_bytes(b'pcd')
            service=object.__new__(PointCloudProcessingService)
            service.result_root=Path(folder)/'temporary'
            def cancel(*args):raise DemoPreempted('Automatic arrival')
            service._ensure_pipeline=lambda:SimpleNamespace(process_file=cancel)
            with self.assertRaises(DemoPreempted):service.process_file(source)

    def make_runtime(self, *, cancel=False):
        from services.lidar_runtime import ResidentLidarRuntime
        runtime=ResidentLidarRuntime();created=[]
        service=SimpleNamespace(result_root=Path('do-not-create-results'),progress_callback=None,
            _pipeline=SimpleNamespace(progress_callback=None))
        def process(path,**kwargs):
            folder=Path(service.result_root)/'job';folder.mkdir(parents=True);created.append(folder)
            cloud=folder/'cloud.txt';np.savetxt(cloud,[[1,2,3,2],[4,5,6,0]])
            (folder/'result.json').write_text('{}')
            service.progress_callback(95,'保存结果')
            return dict(success=True,pcd_path=str(path),result_dir=str(folder),
                result_json_path=str(folder/'result.json'),segmented_cloud_path=str(cloud),
                algorithm_output={'segmented_cloud_path':str(cloud)},boards=[])
        service.process_file=process;runtime._service=service
        runtime.prepare=lambda progress=None:{'resident':True}
        return runtime,service,created

    def test_demo_returns_memory_cloud_and_removes_all_temporary_outputs(self):
        runtime,service,created=self.make_runtime()
        result=runtime.process_demo_file('source.pcd')
        xyz,labels=result['_demo_cloud']
        np.testing.assert_array_equal(xyz,[[1,2,3],[4,5,6]])
        np.testing.assert_array_equal(labels,[2,0])
        self.assertFalse(result['persisted'])
        self.assertNotIn('result_json_path',result);self.assertNotIn('segmented_cloud_path',result)
        self.assertNotIn('result_dir',result)
        self.assertTrue(created);self.assertFalse(created[0].exists())
        self.assertEqual(service.result_root,Path('do-not-create-results'))
        self.assertIsNone(service.progress_callback);self.assertIsNone(service._pipeline.progress_callback)

    def test_cancellation_also_cleans_temp_files_and_detaches_callbacks(self):
        from services.lidar_runtime import DemoPreempted
        runtime,service,created=self.make_runtime()
        def cancel(value,message):
            if value>=90:raise DemoPreempted('Automatic data arrived')
        with self.assertRaises(DemoPreempted):runtime.process_demo_file('source.pcd',progress=cancel)
        if created:self.assertFalse(created[0].exists())
        self.assertEqual(service.result_root,Path('do-not-create-results'))
        self.assertIsNone(service._pipeline.progress_callback)
