"""Plain-text views of radar attributes; unknown values never display as absent."""
from collections.abc import Mapping


def vehicle_attribute_rows(result):
    result = result if isinstance(result, Mapping) else {}
    attrs = result.get('vehicle_classification')
    if not isinstance(attrs, Mapping):
        return [('板型', '待识别'), ('前挡板', '待识别'), ('临时支撑物', '待识别')]
    kind = {'single_board': '单板', 'high_low_board': '高低板'}.get(attrs.get('board_type'), '待确认')
    def presence(report, key):
        report = report if isinstance(report, Mapping) else {}
        if report.get('category') == 'not_applicable':
            return '不适用（单板）'
        value = report.get(key)
        return '有' if value is True else '无' if value is False else '待确认'
    return [('板型', kind), ('前挡板', presence(attrs.get('front_board'), 'has_front_board')),
            ('临时支撑物', presence(attrs.get('temporary_support'), 'has_temporary_support'))]


def vehicle_attribute_summary(result):
    return '  ｜  '.join(f'{key}：{value}' for key, value in vehicle_attribute_rows(result))
