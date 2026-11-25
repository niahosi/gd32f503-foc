"""标准对话框和图表菜单中文显示，不改变协议字段及算法结果键。"""
from PySide6.QtCore import QLibraryInfo, QTranslator


class PlotTranslator(QTranslator):
    def isEmpty(self):
        return False

    def translate(self, context, sourceText, disambiguation=None, n=-1):
        return {
            'View All': '显示全部', 'X axis': '横轴', 'Y axis': '纵轴',
            'Mouse Mode': '鼠标模式', '3 button': '三键模式', '1 button': '单键模式',
            'Auto Range': '自动范围', 'Auto': '自动', 'Manual': '手动',
            'Mouse Enabled': '启用鼠标', 'Link Axis': '关联坐标轴',
            'Invert Axis': '反转坐标轴', 'Grid': '网格', 'Alpha': '透明度',
            'Transforms': '坐标变换', 'Downsample': '降采样', 'Average': '平均',
            'Peak': '峰值', 'Subsample': '抽样', 'Points': '点', 'Export...': '导出…',
            'Plot Options': '图表选项', 'Display': '显示', 'Log X': '横轴对数', 'Log Y': '纵轴对数',
            'Save': '保存', 'Cancel': '取消', 'Close': '关闭', 'OK': '确定',
        }.get(sourceText, '')


def install_chinese(app):
    qt = QTranslator(app)
    qt.load('qtbase_zh_CN', QLibraryInfo.path(QLibraryInfo.LibraryPath.TranslationsPath))
    app.installTranslator(qt)
    plots = PlotTranslator(app)
    app.installTranslator(plots)
    app._chinese_translators = (qt, plots)


def translated_result(value):
    labels = {
        'data_source': '数据来源', 'source_description': '来源说明', 'hardware_data': '采样来自设备通信', 'is_simulation': '使用模型演示',
        'name': '测试名称', 'passed': '通过', 'axes': '各轴结果', 'status': '状态', 'metadata': '元数据',
        'step': '阶跃指标', 'tracking': '跟踪指标', 'config': '测试配置', 'protocol': '通信协议',
        'time_basis': '时间基准', 'rise_time_s': '上升时间_秒', 'overshoot_pct': '超调_百分比',
        'settling_time_s': '调节时间_秒', 'steady_state_error': '稳态误差',
        'max_abs_error': '最大绝对误差', 'rms_error': '误差均方根', 'mean_error': '平均误差',
        'peak_current_a': '峰值电流_A', 'rms_current_a': '电流均方根_A',
        'points': '测量点', 'frequency_hz': '频率_Hz', 'gain_db': '增益_dB', 'phase_deg': '相位_度',
        'bandwidth_hz': '闭环带宽_Hz', 'resonance_hz': '谐振频率_Hz', 'resonance_db': '谐振峰值_dB',
        'j_eq': '等效惯量或惯量电流比', 'b_eq': '等效阻尼或阻尼电流比',
        'coulomb_current': '库仑摩擦电流', 'offset_current': '偏置电流', 'r_squared': '拟合决定系数',
        'units': '单位', 'repeatability': '重复定位', 'records': '逐次记录',
        'duration_s': '时长_秒', 'mode': '控制模式', 'origin': '初始给定', 'amplitude': '幅值',
        'device_ids': '设备地址', 'safety': '安全护栏', 'tracking_error': '误差上限',
        'telemetry_timeout_s': '遥测超时_秒', 'settle_s': '静置时长_秒',
    }
    if isinstance(value, dict):
        return {labels.get(key, key): translated_result(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [translated_result(item) for item in value]
    return value
