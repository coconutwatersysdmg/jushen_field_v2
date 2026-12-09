-- 已有数据库的字段、注释和机械视图由 storage.Database 初始化时幂等升级。
-- 在当前库中执行以下只读语句，核对基础表与字段说明以及机械视图的列含义。
-- 新建空库使用 db/jushen_field_test.sql。
SELECT TABLE_NAME AS 表名, TABLE_COMMENT AS 表说明
FROM information_schema.TABLES
WHERE TABLE_SCHEMA=DATABASE() AND TABLE_TYPE='BASE TABLE'
ORDER BY TABLE_NAME;

SELECT TABLE_NAME AS 表名, COLUMN_NAME AS 字段, COLUMN_TYPE AS 类型, COLUMN_COMMENT AS 字段说明
FROM information_schema.COLUMNS
WHERE TABLE_SCHEMA=DATABASE() AND TABLE_NAME IN
    (SELECT TABLE_NAME FROM information_schema.TABLES
     WHERE TABLE_SCHEMA=DATABASE() AND TABLE_TYPE='BASE TABLE')
ORDER BY TABLE_NAME, ORDINAL_POSITION;

SELECT view_name AS 视图, field_name AS 字段, description AS 说明
FROM result_view_dictionary
ORDER BY view_name, field_position;
