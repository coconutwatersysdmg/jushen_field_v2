/*
 Navicat Premium Data Transfer

 Source Server         : localhost
 Source Server Type    : MySQL
 Source Server Version : 80030
 Source Host           : localhost:3306
 Source Schema         : jushen_field_test

 Target Server Type    : MySQL
 Target Server Version : 80030
 File Encoding         : 65001

 Date: 08/12/2026 16:25:30
*/

SET NAMES utf8mb4;
SET FOREIGN_KEY_CHECKS = 0;

-- ----------------------------
-- Table structure for hik_photo
-- ----------------------------
DROP TABLE IF EXISTS `hik_photo`;
CREATE TABLE `hik_photo`  (
  `photo_id` int(0) NOT NULL AUTO_INCREMENT COMMENT '记录编号，自增',
  `run_id` int(0) NULL DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号',
  `corner_no` tinyint(0) NULL DEFAULT NULL COMMENT '角点编号1~8，Bool@102.0（待确认6：8个位还是一个编号）',
  `photo_path` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '照片路径（待确认11：DB200无此字段，本地留底）',
  `capture_x` double NULL DEFAULT NULL COMMENT '拍照位坐标X Real@104（待确认5：发这组还是结果坐标）',
  `capture_y` double NULL DEFAULT NULL COMMENT '拍照位坐标Y Real@108',
  `capture_z` double NULL DEFAULT NULL COMMENT '拍照位坐标Z Real@112',
  `capture_r` double NULL DEFAULT NULL COMMENT '拍照位坐标R Real@116（待确认2：单位）',
  `result_x` double NULL DEFAULT NULL COMMENT '拍照结果坐标X Real@120（待确认5）',
  `result_y` double NULL DEFAULT NULL COMMENT '拍照结果坐标Y Real@124',
  `result_z` double NULL DEFAULT NULL COMMENT '拍照结果坐标Z Real@128',
  `result_r` double NULL DEFAULT NULL COMMENT '拍照结果坐标R Real@132',
  `captured_at` datetime(0) NULL DEFAULT NULL COMMENT '拍照时间',
  `capture_meta_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `capture_image_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `world_result_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `world_calibration_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `world_coordinate_frame` varchar(30) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `camera_geometry_status` varchar(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `pixel_u` double NULL DEFAULT NULL COMMENT 'YOLO原图角点u像素',
  `pixel_v` double NULL DEFAULT NULL COMMENT 'YOLO原图角点v像素',
  `pose_confidence` double NULL DEFAULT NULL,
  `pose_elapsed_s` double NULL DEFAULT NULL,
  `pose_status` varchar(20) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `pose_error` text CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `pose_pixel_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `pose_image_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `pose_model_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  PRIMARY KEY (`photo_id`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '海康角点表：一个角点一条' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for mech_db200_compare
-- ----------------------------
DROP TABLE IF EXISTS `mech_db200_compare`;
CREATE TABLE `mech_db200_compare`  (
  `compare_id` int(0) NOT NULL AUTO_INCREMENT,
  `run_id` int(0) NULL DEFAULT NULL COMMENT '车次',
  `vehicle_serial` SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号',
  `pallet_id` int(0) NULL DEFAULT NULL COMMENT '托盘',
  `photo_path` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '本次计算用的照片',
  `match_time` datetime(3) NULL DEFAULT NULL COMMENT '配对的叉取上升沿被本机采集的时间',
  `plc_sample_key` char(36) CHARACTER SET ascii NULL UNIQUE COMMENT 'plc_db200_fork_send.sample_key',
  `plc_photo_hash` char(64) CHARACTER SET ascii NULL UNIQUE COMMENT '规范化照片完整路径的SHA-256',
  `our_x` double NULL DEFAULT NULL COMMENT '本机算的插取点X(mm)',
  `our_y` double NULL DEFAULT NULL COMMENT '本机算的插取点Y(mm)',
  `our_z` double NULL DEFAULT NULL COMMENT '本机算的插取点Z(mm)',
  `site_x` double NULL DEFAULT NULL COMMENT 'DB200拍照结果坐标X(插取点,mm)',
  `site_y` double NULL DEFAULT NULL COMMENT 'DB200拍照结果坐标Y(插取点,mm)',
  `site_z` double NULL DEFAULT NULL COMMENT 'DB200拍照结果坐标Z(插取点,mm)',
  `our_capture_x` double NULL COMMENT '本机拍照位X(mm，flange_pose换算)',
  `our_capture_y` double NULL COMMENT '本机拍照位Y(mm，flange_pose换算)',
  `our_capture_z` double NULL COMMENT '本机拍照位Z(mm，flange_pose换算)',
  `site_capture_x` double NULL COMMENT 'DB200拍照位坐标X(mm)',
  `site_capture_y` double NULL COMMENT 'DB200拍照位坐标Y(mm)',
  `site_capture_z` double NULL COMMENT 'DB200拍照位坐标Z(mm)',
  PRIMARY KEY (`compare_id`) USING BTREE,
  INDEX `idx_cmp_run`(`run_id`) USING BTREE,
  INDEX `idx_cmp_time`(`match_time`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 3 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '梅卡本机插取点与DB200现场插取点比对：一个托盘一条' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for pallet_task
-- ----------------------------
DROP TABLE IF EXISTS `pallet_task`;
CREATE TABLE `pallet_task`  (
  `pallet_id` int(0) NOT NULL AUTO_INCREMENT COMMENT '记录编号，自增',
  `run_id` int(0) NULL DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号',
  `round_no` int(0) NULL DEFAULT NULL COMMENT '本车第几托盘，从1开始',
  `pick_photo_path` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '插孔照片路径（待确认11：DB200无此字段）',
  `pick_capture_x` double NULL DEFAULT NULL COMMENT '拍插孔时拍照位坐标X Real@2，清单要求下传',
  `pick_capture_y` double NULL DEFAULT NULL COMMENT '拍照位坐标Y Real@6',
  `pick_capture_z` double NULL DEFAULT NULL COMMENT '拍照位坐标Z Real@10',
  `pick_capture_r` double NULL DEFAULT NULL COMMENT '拍照位坐标R Real@14（待确认2：单位）',
  `pick_result_x` double NULL DEFAULT NULL COMMENT '算法插取坐标X Real@18，清单要求下传',
  `pick_result_y` double NULL DEFAULT NULL COMMENT '插取坐标Y Real@22',
  `pick_result_z` double NULL DEFAULT NULL COMMENT '插取坐标Z Real@26',
  `pick_result_r` double NULL DEFAULT NULL COMMENT '插取坐标R Real@30',
  `place_capture_x` double NULL DEFAULT NULL COMMENT '放货后叉臂停稳拍照位X（待确认7：DB200四组里找不到对应字段）',
  `place_capture_y` double NULL DEFAULT NULL COMMENT '放货后拍照位Y（待确认7）',
  `place_capture_z` double NULL DEFAULT NULL COMMENT '放货后拍照位Z（待确认7）',
  `place_capture_r` double NULL DEFAULT NULL COMMENT '放货后拍照位R（待确认7）',
  `place_photo_path` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '放货后照片路径（待确认11）',
  `pick_done` tinyint(0) NULL DEFAULT NULL COMMENT '插取完成1/0（待确认11：DB200无对应字段）',
  `started_at` datetime(0) NULL DEFAULT NULL COMMENT '本托盘开始时间',
  `finished_at` datetime(0) NULL DEFAULT NULL COMMENT '本托盘结束时间',
  `pick_capture_meta_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `place_capture_meta_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `pick_algorithm_result_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `place_algorithm_result_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL,
  `pick_algorithm_model_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `place_algorithm_model_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `pick_algorithm_image_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `place_algorithm_image_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `pick_site_xyzr_json` varchar(1000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '现场返回的插取点XYZR，与本软件结果分开',
  `pick_captured_at` datetime(3) NULL DEFAULT NULL,
  `place_captured_at` datetime(3) NULL DEFAULT NULL,
  `pick_image_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `place_image_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL,
  `place_plc_json` varchar(1000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '放货位PLC坐标',
  `actual_pose_json` varchar(1000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '货物实际位置',
  `deviation_json` varchar(1000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '实际位置与放货位偏差',
  PRIMARY KEY (`pallet_id`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 2 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '托盘作业表：一个托盘一条' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_corner_rev
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_corner_rev`;
CREATE TABLE `plc_db200_corner_rev`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `处理完毕标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.0',
  `Bool1` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 140.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 141.7',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 142.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 144.0',
  `Int2` smallint(0) NOT NULL COMMENT 'DB200 Int 146.0',
  `Int3` smallint(0) NOT NULL COMMENT 'DB200 Int 148.0',
  `vehicle_cycle_id` INT NULL COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  INDEX `idx_db200_vehicle`(`vehicle_cycle_id`),
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1975 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 视觉角点rev' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_corner_send
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_corner_send`;
CREATE TABLE `plc_db200_corner_send`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `开始处理标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.0',
  `Bool1` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 100.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 101.7',
  `拍照位` smallint(0) NOT NULL COMMENT 'DB200 Int 102.0',
  `拍照位坐标X` double NOT NULL COMMENT 'DB200 Real 104.0',
  `拍照位坐标Y` double NOT NULL COMMENT 'DB200 Real 108.0',
  `拍照位坐标Z` double NOT NULL COMMENT 'DB200 Real 112.0',
  `拍照位坐标R` double NOT NULL COMMENT 'DB200 Real 116.0',
  `拍照结果坐标X` double NOT NULL COMMENT 'DB200 Real 120.0',
  `拍照结果坐标Y` double NOT NULL COMMENT 'DB200 Real 124.0',
  `拍照结果坐标Z` double NOT NULL COMMENT 'DB200 Real 128.0',
  `拍照结果坐标R` double NOT NULL COMMENT 'DB200 Real 132.0',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 136.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 138.0',
  `vehicle_cycle_id` INT NULL COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  INDEX `idx_db200_vehicle`(`vehicle_cycle_id`),
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1975 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 视觉角点send' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_fork_rev
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_fork_rev`;
CREATE TABLE `plc_db200_fork_rev`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `处理完毕标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.0',
  `Bool1` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 40.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 41.7',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 42.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 44.0',
  `Int2` smallint(0) NOT NULL COMMENT 'DB200 Int 46.0',
  `Int3` smallint(0) NOT NULL COMMENT 'DB200 Int 48.0',
  `vehicle_cycle_id` INT NULL COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  `pallet_seq` INT UNSIGNED NULL COMMENT '本车第几个叉取上升沿，从1开始',
  INDEX `idx_db200_vehicle`(`vehicle_cycle_id`, `pallet_seq`),
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1975 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 视觉引导叉取rev' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_fork_send
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_fork_send`;
CREATE TABLE `plc_db200_fork_send`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `开始处理标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.0',
  `Bool1` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 0.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 1.7',
  `拍照位坐标X` double NOT NULL COMMENT 'DB200 Real 2.0',
  `拍照位坐标Y` double NOT NULL COMMENT 'DB200 Real 6.0',
  `拍照位坐标Z` double NOT NULL COMMENT 'DB200 Real 10.0',
  `拍照位坐标R` double NOT NULL COMMENT 'DB200 Real 14.0',
  `拍照结果坐标X` double NOT NULL COMMENT 'DB200 Real 18.0',
  `拍照结果坐标Y` double NOT NULL COMMENT 'DB200 Real 22.0',
  `拍照结果坐标Z` double NOT NULL COMMENT 'DB200 Real 26.0',
  `拍照结果坐标R` double NOT NULL COMMENT 'DB200 Real 30.0',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 34.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 36.0',
  `Int2` smallint(0) NOT NULL COMMENT 'DB200 Int 38.0',
  `vehicle_cycle_id` INT NULL COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  `pallet_seq` INT UNSIGNED NULL COMMENT '本车第几个叉取上升沿，从1开始',
  INDEX `idx_db200_vehicle`(`vehicle_cycle_id`, `pallet_seq`),
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 视觉引导叉取send' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_radar_rev
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_radar_rev`;
CREATE TABLE `plc_db200_radar_rev`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `处理完毕标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.0',
  `Bool1` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 310.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 311.7',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 312.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 314.0',
  `Int2` smallint(0) NOT NULL COMMENT 'DB200 Int 316.0',
  `Int3` smallint(0) NOT NULL COMMENT 'DB200 Int 318.0',
  `vehicle_cycle_id` INT NULL COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  INDEX `idx_db200_vehicle`(`vehicle_cycle_id`),
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1975 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 雷达数据rev' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_radar_send
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_radar_send`;
CREATE TABLE `plc_db200_radar_send`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `开始处理标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.0',
  `高低板车标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 150.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 151.7',
  `有无垫木` smallint(0) NOT NULL COMMENT 'DB200 Int 152.0',
  `有前挡板` smallint(0) NOT NULL COMMENT 'DB200 Int 154.0',
  `长度` int(0) NOT NULL COMMENT 'DB200 DInt 156.0',
  `宽度` int(0) NOT NULL COMMENT 'DB200 DInt 160.0',
  `高度` int(0) NOT NULL COMMENT 'DB200 DInt 164.0',
  `偏转角度` int(0) NOT NULL COMMENT 'DB200 DInt 168.0',
  `前车板长度` int(0) NOT NULL COMMENT 'DB200 DInt 172.0',
  `前车板宽度` int(0) NOT NULL COMMENT 'DB200 DInt 176.0',
  `前车板高度` int(0) NOT NULL COMMENT 'DB200 DInt 180.0',
  `后车板长度` int(0) NOT NULL COMMENT 'DB200 DInt 184.0',
  `后车板宽度` int(0) NOT NULL COMMENT 'DB200 DInt 188.0',
  `后车板高度` int(0) NOT NULL COMMENT 'DB200 DInt 192.0',
  `坐标X1` int(0) NOT NULL COMMENT 'DB200 DInt 196.0',
  `坐标Y1` int(0) NOT NULL COMMENT 'DB200 DInt 200.0',
  `坐标Z1` int(0) NOT NULL COMMENT 'DB200 DInt 204.0',
  `坐标X2` int(0) NOT NULL COMMENT 'DB200 DInt 208.0',
  `坐标Y2` int(0) NOT NULL COMMENT 'DB200 DInt 212.0',
  `坐标Z2` int(0) NOT NULL COMMENT 'DB200 DInt 216.0',
  `坐标X3` int(0) NOT NULL COMMENT 'DB200 DInt 220.0',
  `坐标Y3` int(0) NOT NULL COMMENT 'DB200 DInt 224.0',
  `坐标Z3` int(0) NOT NULL COMMENT 'DB200 DInt 228.0',
  `坐标X4` int(0) NOT NULL COMMENT 'DB200 DInt 232.0',
  `坐标Y4` int(0) NOT NULL COMMENT 'DB200 DInt 236.0',
  `坐标Z4` int(0) NOT NULL COMMENT 'DB200 DInt 240.0',
  `坐标X5` int(0) NOT NULL COMMENT 'DB200 DInt 244.0',
  `坐标Y5` int(0) NOT NULL COMMENT 'DB200 DInt 248.0',
  `坐标Z5` int(0) NOT NULL COMMENT 'DB200 DInt 252.0',
  `坐标X6` int(0) NOT NULL COMMENT 'DB200 DInt 256.0',
  `坐标Y6` int(0) NOT NULL COMMENT 'DB200 DInt 260.0',
  `坐标Z6` int(0) NOT NULL COMMENT 'DB200 DInt 264.0',
  `坐标X7` int(0) NOT NULL COMMENT 'DB200 DInt 268.0',
  `坐标Y7` int(0) NOT NULL COMMENT 'DB200 DInt 272.0',
  `坐标Z7` int(0) NOT NULL COMMENT 'DB200 DInt 276.0',
  `坐标X8` int(0) NOT NULL COMMENT 'DB200 DInt 280.0',
  `坐标Y8` int(0) NOT NULL COMMENT 'DB200 DInt 284.0',
  `坐标Z8` int(0) NOT NULL COMMENT 'DB200 DInt 288.0',
  `人工补偿AxE1` int(0) NOT NULL COMMENT 'DB200 DInt 292.0',
  `人工补偿AxE2` int(0) NOT NULL COMMENT 'DB200 DInt 296.0',
  `人工补偿Ay` int(0) NOT NULL COMMENT 'DB200 DInt 300.0',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 304.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 306.0',
  `Int2` smallint(0) NOT NULL COMMENT 'DB200 Int 308.0',
  `vehicle_cycle_id` INT NULL UNIQUE COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  `radar_data_at` DATETIME(3) NULL COMMENT '本车首次观测到151.0时的雷达采集时间',
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1975 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 雷达数据send' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_verticality_rev
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_verticality_rev`;
CREATE TABLE `plc_db200_verticality_rev`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `处理完毕标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.0',
  `Bool1` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 90.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 91.7',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 92.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 94.0',
  `Int2` smallint(0) NOT NULL COMMENT 'DB200 Int 96.0',
  `Int3` smallint(0) NOT NULL COMMENT 'DB200 Int 98.0',
  `vehicle_cycle_id` INT NULL COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  INDEX `idx_db200_vehicle`(`vehicle_cycle_id`),
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1975 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 视觉垂直度rev' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_verticality_send
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_verticality_send`;
CREATE TABLE `plc_db200_verticality_send`  (
  `id` bigint(0) UNSIGNED NOT NULL AUTO_INCREMENT,
  `sample_key` char(36) CHARACTER SET ascii COLLATE ascii_general_ci NOT NULL COMMENT '采样唯一标识',
  `endpoint` varchar(2048) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NOT NULL COMMENT '采集的 OPC UA 地址',
  `received_at` datetime(3) NOT NULL COMMENT '本机采集时间',
  `开始处理标志` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.0',
  `Bool1` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.1',
  `Bool2` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.2',
  `Bool3` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.3',
  `Bool4` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.4',
  `Bool5` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.5',
  `Bool6` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.6',
  `Bool7` tinyint(1) NOT NULL COMMENT 'DB200 Bool 50.7',
  `Bool8` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.0',
  `Bool9` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.1',
  `Bool10` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.2',
  `Bool11` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.3',
  `Bool12` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.4',
  `Bool13` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.5',
  `Bool14` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.6',
  `Bool15` tinyint(1) NOT NULL COMMENT 'DB200 Bool 51.7',
  `中心点_偏转0` double NOT NULL COMMENT 'DB200 Real 52.0',
  `中心点_偏转1` double NOT NULL COMMENT 'DB200 Real 56.0',
  `Int0` smallint(0) NOT NULL COMMENT 'DB200 Int 60.0',
  `Int1` smallint(0) NOT NULL COMMENT 'DB200 Int 62.0',
  `Int2` smallint(0) NOT NULL COMMENT 'DB200 Int 64.0',
  `Int3` smallint(0) NOT NULL COMMENT 'DB200 Int 66.0',
  `Int4` smallint(0) NOT NULL COMMENT 'DB200 Int 68.0',
  `Int5` smallint(0) NOT NULL COMMENT 'DB200 Int 70.0',
  `Int6` smallint(0) NOT NULL COMMENT 'DB200 Int 72.0',
  `Int7` smallint(0) NOT NULL COMMENT 'DB200 Int 74.0',
  `Int8` smallint(0) NOT NULL COMMENT 'DB200 Int 76.0',
  `Int9` smallint(0) NOT NULL COMMENT 'DB200 Int 78.0',
  `Int10` smallint(0) NOT NULL COMMENT 'DB200 Int 80.0',
  `Int11` smallint(0) NOT NULL COMMENT 'DB200 Int 82.0',
  `Int12` smallint(0) NOT NULL COMMENT 'DB200 Int 84.0',
  `Int13` smallint(0) NOT NULL COMMENT 'DB200 Int 86.0',
  `Int14` smallint(0) NOT NULL COMMENT 'DB200 Int 88.0',
  `vehicle_cycle_id` INT NULL COMMENT '本周期的vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '来自PLC DBW304的车号；待编号时为空',
  INDEX `idx_db200_vehicle`(`vehicle_cycle_id`),
  PRIMARY KEY (`id`) USING BTREE,
  UNIQUE INDEX `uq_sample_key`(`sample_key`) USING BTREE,
  INDEX `idx_received_at`(`received_at`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1975 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = 'DB200 视觉垂直度send' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for plc_db200_vehicle_state
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_vehicle_state`;
CREATE TABLE `plc_db200_vehicle_state` (
    source_hash BINARY(32) NOT NULL PRIMARY KEY,
    active_run_id INT NULL, pending_run_id INT NULL, last_run_id INT NULL,
    active_serial SMALLINT NULL, last_serial SMALLINT NULL,
    photo_high BOOLEAN NOT NULL DEFAULT 0, end_high BOOLEAN NOT NULL DEFAULT 0
) ENGINE=InnoDB COMMENT='每个PLC来源的在途车、待开始车及最近结束车';

-- ----------------------------
-- Table structure for plc_db200_vehicle_receipt
-- ----------------------------
DROP TABLE IF EXISTS `plc_db200_vehicle_receipt`;
CREATE TABLE `plc_db200_vehicle_receipt` (
    source_hash BINARY(32) NOT NULL, poll_key CHAR(36) CHARACTER SET ascii NOT NULL,
    signals_json TEXT NOT NULL, PRIMARY KEY(source_hash,poll_key)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COMMENT='采集事务重试时复用已提交结果';

-- ----------------------------
-- Table structure for radar_db200_link
-- ----------------------------
DROP TABLE IF EXISTS `radar_db200_link`;
CREATE TABLE `radar_db200_link`  (
  `link_id` int(0) NOT NULL AUTO_INCREMENT,
  `run_id` int(0) NULL DEFAULT NULL COMMENT '车次（本机侧写入时带）',
  `vehicle_serial` SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号',
  `measure_id` int(0) NULL DEFAULT NULL COMMENT '本机雷达记录 radar_measure.measure_id',
  `sample_key` char(36) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT 'DB200 采样标识 plc_db200_radar_send.sample_key',
  `match_time` datetime(3) NULL DEFAULT NULL COMMENT '对齐到本机时钟的配对时间：本机侧=scan_time+偏移，DB侧=received_at',
  `scan_time` datetime(3) NULL DEFAULT NULL COMMENT '本机 PCD 扫描时间（文件名时间）',
  `db_received_at` datetime(3) NULL DEFAULT NULL COMMENT 'DB200 received_at',
  `time_gap_s` double NULL DEFAULT NULL COMMENT '两路对齐后的时间差秒（配对质量，非结果值）',
  PRIMARY KEY (`link_id`) USING BTREE,
  INDEX `idx_link_run`(`run_id`) USING BTREE,
  INDEX `idx_link_measure`(`measure_id`) USING BTREE,
  INDEX `idx_link_sample`(`sample_key`) USING BTREE,
  INDEX `idx_link_time`(`match_time`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 3 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '雷达本机记录与DB200现场记录的对应关系：只存谁配谁+配对时间，不算数值差异' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for radar_measure
-- ----------------------------
DROP TABLE IF EXISTS `radar_measure`;
CREATE TABLE `radar_measure`  (
  `measure_id` int(0) NOT NULL AUTO_INCREMENT COMMENT '记录编号，自增',
  `run_id` int(0) NULL DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号',
  `high_low_board_flag` tinyint(0) NULL DEFAULT NULL COMMENT '高低板车标志 Bool@150.1（待确认1：1是高低板还是平板）',
  `has_dunnage` int(0) NULL DEFAULT NULL COMMENT '有无垫木 Int@152，1=有 2=无',
  `has_front_baffle` int(0) NULL DEFAULT NULL COMMENT '有前挡板 Int@154，1=有 2=无',
  `length` int(0) NULL DEFAULT NULL COMMENT '底板长 DInt@156（待确认2：单位）',
  `width` int(0) NULL DEFAULT NULL COMMENT '底板宽 DInt@160（待确认2：单位）',
  `height` int(0) NULL DEFAULT NULL COMMENT '底板高 DInt@164（待确认2：单位）',
  `deflection_angle` int(0) NULL DEFAULT NULL COMMENT '偏转角度 DInt@168（待确认2：度和单位）',
  `front_board_length` int(0) NULL DEFAULT NULL COMMENT '前车板长 DInt@172（待确认3：要不要存）',
  `front_board_width` int(0) NULL DEFAULT NULL COMMENT '前车板宽 DInt@176（待确认3）',
  `front_board_height` int(0) NULL DEFAULT NULL COMMENT '前车板高 DInt@180（待确认3）',
  `rear_board_length` int(0) NULL DEFAULT NULL COMMENT '后车板长 DInt@184（待确认3）',
  `rear_board_width` int(0) NULL DEFAULT NULL COMMENT '后车板宽 DInt@188（待确认3）',
  `rear_board_height` int(0) NULL DEFAULT NULL COMMENT '后车板高 DInt@192（待确认3）',
  `corners_json` varchar(2000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '8个角点坐标，顺序X1,Y1,Z1...X8,Y8,Z8，对应DInt@196~288共24个数',
  `comp_axe1` int(0) NULL DEFAULT NULL COMMENT '人工补偿AxE1 DInt@292，正数=更靠近车头（待确认4）',
  `comp_axe2` int(0) NULL DEFAULT NULL COMMENT '人工补偿AxE2 DInt@296，正数=更靠近车头（待确认4）',
  `comp_ay` int(0) NULL DEFAULT NULL COMMENT '人工补偿Ay DInt@300，正数=更靠近驾驶室（待确认4）',
  `point_cloud_path` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '原始点云路径（待确认11：DB200无此字段，本地留底）',
  `scan_time` datetime(0) NULL DEFAULT NULL COMMENT '扫描时间',
  `measured_at` datetime(0) NULL DEFAULT NULL COMMENT '测量完成时间',
  `source_mode` varchar(12) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT 'automatic/manual',
  `source_file_name` varchar(255) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '原始点云文件名',
  `file_signature` char(64) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '提交时的文件版本',
  `processing_status` varchar(20) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT 'queued/running/completed/partial/failed',
  `processing_error` text CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL COMMENT '处理失败或复核原因',
  `result_json_path` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '完整算法结果文件',
  `segmented_cloud_path` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '完整分割点云文件',
  `algorithm_result_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL COMMENT '本软件完整计算结果',
  `reference_result_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL COMMENT '现场参考数据，未接入留空',
  `comparison_json` longtext CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL COMMENT '同坐标系下的比对结果，未对齐留空',
  `rough_corners_json` varchar(2000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '雷达粗角点留底',
  `hik_guide_json` varchar(2000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '海康引导坐标留底',
  `manual_compensation_json` varchar(500) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '人工补偿汇总留底',
  PRIMARY KEY (`measure_id`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 14 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '底板测量表：一辆车一条' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for transfer_log
-- ----------------------------
DROP TABLE IF EXISTS `transfer_log`;
CREATE TABLE `transfer_log`  (
  `transfer_id` int(0) NOT NULL AUTO_INCREMENT COMMENT '记录编号，自增',
  `run_id` int(0) NULL DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号',
  `pallet_id` int(0) NULL DEFAULT NULL COMMENT '托盘编号；车级数据为空',
  `group_code` varchar(30) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '数据组：RADAR/VISION_CORNER/VISION_FORK/VERTICALITY',
  `payload_json` varchar(4000) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '当时写进DB200 send区的值快照（待确认9：DB200是变量不是报文）',
  `sent_at` datetime(0) NULL DEFAULT NULL COMMENT '发出时间，置开始处理标志的时刻',
  `ack_received` tinyint(0) NULL DEFAULT NULL COMMENT '收到接收数据了吗1/0，对应rev区处理完毕标志；流程只认这个',
  `parse_status` varchar(20) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '解析结果：只记录不挡流程（待确认10：DB200无此字段）',
  `step_code` varchar(30) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '对应流程图步骤',
  PRIMARY KEY (`transfer_id`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '下传记录表：每次下传一条' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for vehicle_run
-- ----------------------------
DROP TABLE IF EXISTS `vehicle_run`;
CREATE TABLE `vehicle_run`  (
  `run_id` int(0) NOT NULL AUTO_INCREMENT COMMENT '记录编号，自增1,2,3',
  `vehicle_type` varchar(50) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '车型：平板/高低板（待确认1：与DB200高低板标志的关系）',
  `plate_no` varchar(50) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '车牌号（待确认11：清单和DB200都没提，可删）',
  `start_time` datetime(0) NULL DEFAULT NULL COMMENT '开始时间',
  `end_time` datetime(0) NULL DEFAULT NULL COMMENT '结束时间',
  `status` varchar(20) CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL DEFAULT NULL COMMENT '状态：进行中/已完成/中止',
  `vehicle_serial` SMALLINT NULL COMMENT 'PLC雷达流水号，1至30000循环',
  `plc_endpoint` VARCHAR(2048) NULL COMMENT '由该PLC采集流程建立的车次',
  PRIMARY KEY (`run_id`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 2 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '车次表：一辆车一条' ROW_FORMAT = Dynamic;

-- ----------------------------
-- Table structure for verticality_check
-- ----------------------------
DROP TABLE IF EXISTS `verticality_check`;
CREATE TABLE `verticality_check`  (
  `check_id` int(0) NOT NULL AUTO_INCREMENT COMMENT '记录编号，自增',
  `run_id` int(0) NULL DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `vehicle_serial` SMALLINT NULL COMMENT '所属车次从PLC DBW304读取的流水号',
  `pallet_id` int(0) NULL DEFAULT NULL COMMENT '托盘编号（待确认8：这组是车级还是托盘级）',
  `center_deflect_0` int(0) NULL DEFAULT NULL COMMENT '中心点偏转0：上下两拖丝包前后偏差mm DInt@52，上层右超出下层为正',
  `center_deflect_1` int(0) NULL DEFAULT NULL COMMENT '中心点偏转1：上下两拖丝包左右偏差mm DInt@56，上层比下层远离相机为正',
  `captured_at` datetime(0) NULL DEFAULT NULL COMMENT '检测时间（待确认11：是不是步骤10的偏差）',
  PRIMARY KEY (`check_id`) USING BTREE
) ENGINE = InnoDB AUTO_INCREMENT = 1 CHARACTER SET = utf8mb4 COLLATE = utf8mb4_unicode_ci COMMENT = '垂直度表：对应DB200视觉垂直度组' ROW_FORMAT = Dynamic;

SET FOREIGN_KEY_CHECKS = 1;
