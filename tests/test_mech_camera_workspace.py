import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest

from PySide6.QtCore import QObject,Signal
from PySide6.QtGui import QImage,QColor
from PySide6.QtWidgets import QApplication

from camera_workspace import CornerImageView
from mech_camera_workspace import MechCameraWorkspace,pallet_slot
from services.mech_capture_store import MechCaptureStore


class Processor(QObject):
    completed=Signal(dict)
    def __init__(self):super().__init__();self.jobs=[]
    def submit(self,job):self.jobs.append(job)


class MemoryDB:
    def __init__(self):self.rows=[]
    def fetch(self,table,**kwargs):return list(self.rows)
    def insert(self,table,fields):
        key=len(self.rows)+1;self.rows.append(dict(fields,pallet_id=key));return key
    def update(self,table,column,key,fields):
        next(row for row in self.rows if row[column]==key).update(fields)


class MechTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def rows(self,folder,run=42,count=4):
        rows=[]
        for number in range(1,count+1):
            row=dict(pallet_id=run*100+number,run_id=run,round_no=number)
            for phase in ('pick','place'):
                path=Path(folder)/f'{run}-{phase}-{number}.png'
                image=QImage(80,60,QImage.Format.Format_RGB888);image.fill(QColor('gray'));image.save(str(path))
                row[phase+'_photo_path']=str(path)
                row[phase+'_capture_x']=number+(100 if phase=='place' else 0)
            rows.append(row)
        return rows

    def test_twelve_scrollable_rows_with_right_first_and_shared_phase_positions(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                for page in view.pages.values():page.resize(780,620);page.show()
                view.sync(list(reversed(rows)),42,default_count=22);self.app.processEvents()
                for phase,page in view.pages.items():
                    view.set_phase(phase);self.app.processEvents()
                    self.assertEqual(len(page.row_labels),12)
                    for number in (1,2,3,4,21,22):
                        row,column,_,_=page.grid.getItemPosition(page.grid.indexOf(page.cards[number]))
                        slot=pallet_slot(number);self.assertEqual((row,column),(slot[0],slot[1]+1))
                    self.assertGreater(page.scroll.verticalScrollBar().maximum(),0)
                view.set_phase('pick');view.select_round(4);self.assertIn('pick-4',view.current_path)
                view.set_phase('place');self.assertIn('place-4',view.current_path)
                self.assertEqual(view.current_record['place_capture_x'],104)
                self.assertEqual(view.current_record['run_id'],42)
                self.assertEqual(len(processor.jobs),8)
                view.sync(rows,42,default_count=22);self.assertEqual(len(processor.jobs),8)
            finally:view.shutdown()

    def test_old_workflow_completion_and_unbound_files_do_not_fill_new_slots(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder,count=1);new=self.rows(folder,run=43,count=1)
            processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view.receive_image(rows[0]['pick_photo_path']);view.sync([],42)
                self.assertFalse(processor.jobs);self.assertFalse(view._records)
                view.sync(rows,42);old=processor.jobs[0]
                view.sync(rows+new,43)
                image=QImage(80,60,QImage.Format.Format_RGB888);image.fill(QColor('red'))
                view.on_processed(dict(job=old),image)
                self.assertTrue(view.pages['pick'].cards[1].image.image.isNull())
                self.assertEqual(view.current_record['run_id'],43)
            finally:view.shutdown()

    def test_changed_image_clears_slot_instead_of_using_previous_capture_record(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder,count=1);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                rows[0]['pick_image_signature']='old-signature';view.sync(rows,42)
                self.assertNotIn(('pick',1),view._jobs)
                self.assertIn('核对',view.pages['pick'].cards[1].state.text())
                self.assertTrue(view.pages['pick'].cards[1].image.image.isNull())
            finally:view.shutdown()

    def test_completed_decode_cannot_display_after_file_is_overwritten_before_ui_delivery(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder,count=1);processor=Processor();view=MechCameraWorkspace(processor,CornerImageView)
            try:
                view.sync(rows,42);job=next(j for j in processor.jobs if j['phase']=='pick')
                image=QImage(81,60,QImage.Format.Format_RGB888);image.fill(QColor('red'))
                image.save(job['path'])
                view.on_processed(dict(job=job),image)
                self.assertTrue(view.pages['pick'].cards[1].image.image.isNull())
                self.assertNotIn(('pick',1),view._results)
            finally:view.shutdown()

    def test_phase_intake_merges_by_workflow_row_side_and_keeps_site_result_separate(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder,count=1);db=MemoryDB();store=MechCaptureStore(db)
            place=store.register(rows[0]['place_photo_path'],'place',run_id=42,row_no=11,side='left',capture_pose=[10,20,30,40])
            db.rows[0]['pick_result_x']=999
            pick=store.register(rows[0]['pick_photo_path'],'pick',run_id=42,row_no=11,side='left',
                capture_pose=[1,2,3,4],site_pick_pose=[5,6,7])
            self.assertEqual(place['pallet_id'],pick['pallet_id']);self.assertEqual(len(db.rows),1)
            self.assertEqual(db.rows[0]['round_no'],22)
            self.assertIsNone(db.rows[0]['pick_result_x'])
            self.assertEqual(json.loads(db.rows[0]['pick_site_xyzr_json']),[5,6,7])
            self.assertEqual(db.rows[0]['place_capture_x'],10)
            other=store.register(rows[0]['pick_photo_path'],'pick',run_id=43,row_no=11,side='left')
            self.assertNotEqual(other['pallet_id'],pick['pallet_id'])

    def test_dynamic_intake_rejects_site_computation_and_conflicting_photo_pose(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder,count=1);db=MemoryDB();store=MechCaptureStore(db);path=rows[0]['place_photo_path']
            with self.assertRaises(ValueError):
                store.register(path,'place',run_id=42,row_no=1,side='right',site_pick_pose=[1,2,3,4])
            self.assertFalse(db.rows)
            store.register(path,'place',run_id=42,row_no=1,side='right',capture_pose=[1,2,3,4])
            with self.assertRaises(ValueError):
                store.register(path,'place',run_id=42,row_no=1,side='right',capture_pose=[9,2,3,4])
            self.assertEqual(db.rows[0]['place_capture_x'],1)

    def test_path_only_selection_refuses_ambiguous_reused_capture_filename(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder,count=1);row=rows[0];row['place_photo_path']=row['pick_photo_path']
            view=MechCameraWorkspace(Processor(),CornerImageView)
            try:
                view.sync(rows,42)
                self.assertFalse(view.select_path(row['pick_photo_path']))
            finally:view.shutdown()

    def test_legacy_record_without_signature_cannot_adopt_replacement_pixels_with_old_pose(self):
        with TemporaryDirectory() as folder:
            path=self.rows(folder,count=1)[0]['pick_photo_path'];db=MemoryDB()
            db.rows=[dict(pallet_id=1,run_id=42,round_no=1,pick_photo_path=path,
                pick_capture_x=1,pick_capture_y=2,pick_capture_z=3,pick_capture_r=4)]
            store=MechCaptureStore(db)
            with self.assertRaises(ValueError):store.register(path,'pick',run_id=42,row_no=1,side='right')
            self.assertNotIn('pick_image_signature',db.rows[0])

    def test_twenty_four_positions_persist_both_phases_without_overwriting_neighbors(self):
        with TemporaryDirectory() as folder:
            rows=self.rows(folder,count=24);db=MemoryDB();store=MechCaptureStore(db)
            for n in range(24,0,-1):
                row_no=(n+1)//2;side='right' if n%2 else 'left'
                store.register(rows[n-1]['place_photo_path'],'place',run_id=42,row_no=row_no,side=side,capture_pose=[n+100,2,3,4])
                store.register(rows[n-1]['pick_photo_path'],'pick',run_id=42,row_no=row_no,side=side,
                    capture_pose=[n,2,3,4],site_pick_pose=[n+200,5,6])
            self.assertEqual(len(db.rows),24)
            for row in db.rows:
                n=row['round_no']
                self.assertEqual(row['pick_capture_x'],n)
                self.assertEqual(row['place_capture_x'],n+100)
                self.assertEqual(json.loads(row['pick_site_xyzr_json']),[n+200,5,6])


if __name__=='__main__':unittest.main()
