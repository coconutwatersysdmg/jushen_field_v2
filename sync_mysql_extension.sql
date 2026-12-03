-- 新流程比原 DB200 建表脚本多出的字段。
-- storage.py 首次启动会自动检查并补上这些列；本脚本仅作为 Navicat 手工同步参考。
-- 目标库：jushen_field_test。均为可空扩展字段，标"待确认"的等甲方回复后可再调整。

ALTER TABLE `radar_measure`
  ADD COLUMN `rough_corners_json` VARCHAR(2000) NULL DEFAULT NULL COMMENT '雷达粗角点留底（ER图有，DB200无）',
  ADD COLUMN `hik_guide_json` VARCHAR(2000) NULL DEFAULT NULL COMMENT '海康引导坐标留底（ER图有，DB200无）',
  ADD COLUMN `manual_compensation_json` VARCHAR(500) NULL DEFAULT NULL COMMENT '人工补偿汇总留底（AxE1/AxE2/Ay）';

ALTER TABLE `pallet_task`
  ADD COLUMN `place_plc_json` VARCHAR(1000) NULL DEFAULT NULL COMMENT '放货位PLC坐标（步骤⑧）',
  ADD COLUMN `actual_pose_json` VARCHAR(1000) NULL DEFAULT NULL COMMENT '货物实际位置（步骤⑩）',
  ADD COLUMN `deviation_json` VARCHAR(1000) NULL DEFAULT NULL COMMENT '实际位置与放货位偏差（步骤⑩）';

ALTER TABLE `transfer_log`
  ADD COLUMN `step_code` VARCHAR(30) NULL DEFAULT NULL COMMENT '对应流程图步骤，便于追溯';
