import sys
import serial
import serial.tools.list_ports
from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph as pg


LIGHT_LAB_STYLE = """
QMainWindow, QWidget {
    background-color: #F4F6F9;
    color: #0F172A;
    font-family: "Segoe UI", Arial, sans-serif;
    font-size: 13px;
}

QFrame#Card {
    background-color: #FFFFFF;
    border: 1px solid #E2E8F0;
    border-radius: 12px;
}

QLabel#SectionTitle {
    color: #475569;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.6px;
}

QLabel#SubLabel {
    color: #64748B;
    font-size: 11px;
}

QComboBox, QDoubleSpinBox {
    background-color: #F8FAFC;
    border: 1px solid #CBD5E1;
    border-radius: 8px;
    padding: 6px 10px;
    color: #0F172A;
    font-weight: 600;
}

QComboBox:focus, QDoubleSpinBox:focus {
    border: 1.5px solid #4F46E5;
    background-color: #FFFFFF;
}

QComboBox QAbstractItemView {
    background-color: #FFFFFF;
    color: #0F172A;
    selection-background-color: #E0E7FF;
    selection-color: #312E81;
    border: 1px solid #CBD5E1;
}

QPushButton {
    background-color: #F1F5F9;
    border: 1px solid #CBD5E1;
    border-radius: 8px;
    padding: 7px 14px;
    font-weight: 600;
    color: #334155;
}

QPushButton:hover {
    background-color: #E2E8F0;
    border-color: #94A3B8;
}

QPushButton#BtnConnect {
    background-color: #4F46E5;
    border: none;
    color: #FFFFFF;
}

QPushButton#BtnConnect:hover {
    background-color: #4338CA;
}

QPushButton#BtnStop {
    background-color: #E11D48;
    border: none;
    color: #FFFFFF;
    padding: 9px 14px;
}

QPushButton#BtnStop:hover {
    background-color: #BE123C;
}

QSlider::groove:horizontal {
    height: 8px;
    background: #E2E8F0;
    border-radius: 4px;
}

QSlider::sub-page:horizontal {
    background: #4F46E5;
    border-radius: 4px;
}

QSlider::handle:horizontal {
    background: #FFFFFF;
    border: 2.5px solid #4F46E5;
    width: 18px;
    height: 18px;
    margin: -6px 0;
    border-radius: 10px;
}

QSlider::handle:horizontal:hover {
    background: #EEF2FF;
}
"""


class DashboardPIDMonitor(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Panel de Control PID — Motor DC (STM32 USB-CDC)")
        self.resize(1040, 620)
        self.setMinimumSize(900, 560)
        self.setStyleSheet(LIGHT_LAB_STYLE)

        self.ser = None
        self.max_points = 200
        self.setpoint_data = [0.0] * self.max_points
        self.rpm_data = [0.0] * self.max_points

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        root_layout = QtWidgets.QHBoxLayout(central)
        root_layout.setContentsMargins(16, 16, 16, 16)
        root_layout.setSpacing(16)

        # =========================================================
        # COLUMNA IZQUIERDA: Panel Lateral de Controles (310 px)
        # =========================================================
        sidebar = QtWidgets.QWidget()
        sidebar.setFixedWidth(310)
        sidebar_layout = QtWidgets.QVBoxLayout(sidebar)
        sidebar_layout.setContentsMargins(0, 0, 0, 0)
        sidebar_layout.setSpacing(12)

        # --- Tarjeta 1: Conexión USB-CDC ---
        card_conn = QtWidgets.QFrame()
        card_conn.setObjectName("Card")
        conn_layout = QtWidgets.QVBoxLayout(card_conn)
        conn_layout.setContentsMargins(14, 14, 14, 14)
        conn_layout.setSpacing(10)

        conn_header = QtWidgets.QHBoxLayout()
        lbl_conn_title = QtWidgets.QLabel("CONEXIÓN USB-CDC")
        lbl_conn_title.setObjectName("SectionTitle")
        conn_header.addWidget(lbl_conn_title)
        conn_header.addStretch()

        self.lbl_conn_badge = QtWidgets.QLabel("Desconectado")
        self.lbl_conn_badge.setStyleSheet(
            "background-color: #FEE2E2; color: #991B1B; padding: 3px 9px; "
            "border-radius: 10px; font-size: 11px; font-weight: 700;"
        )
        conn_header.addWidget(self.lbl_conn_badge)
        conn_layout.addLayout(conn_header)

        self.port_combo = QtWidgets.QComboBox()
        conn_layout.addWidget(self.port_combo)

        conn_btns = QtWidgets.QHBoxLayout()
        conn_btns.setSpacing(8)
        self.btn_refresh = QtWidgets.QPushButton("Actualizar")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        conn_btns.addWidget(self.btn_refresh)

        self.btn_connect = QtWidgets.QPushButton("Conectar")
        self.btn_connect.setObjectName("BtnConnect")
        self.btn_connect.clicked.connect(self.toggle_connection)
        conn_btns.addWidget(self.btn_connect, stretch=1)
        conn_layout.addLayout(conn_btns)

        sidebar_layout.addWidget(card_conn)

        # --- Tarjeta 2: Setpoint (Slider + Stop) ---
        card_sp = QtWidgets.QFrame()
        card_sp.setObjectName("Card")
        sp_layout = QtWidgets.QVBoxLayout(card_sp)
        sp_layout.setContentsMargins(14, 14, 14, 14)
        sp_layout.setSpacing(10)

        lbl_sp_title = QtWidgets.QLabel("REFERENCIA (SETPOINT)")
        lbl_sp_title.setObjectName("SectionTitle")
        sp_layout.addWidget(lbl_sp_title)

        self.lbl_sp_val = QtWidgets.QLabel("0 RPM")
        self.lbl_sp_val.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_sp_val.setFont(QtGui.QFont("Segoe UI", 22, QtGui.QFont.Bold))
        self.lbl_sp_val.setStyleSheet("color: #4F46E5; padding: 4px 0;")
        sp_layout.addWidget(self.lbl_sp_val)

        self.slider_sp = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.slider_sp.setRange(-100, 100)
        self.slider_sp.setValue(0)
        self.slider_sp.valueChanged.connect(self.on_slider_changed)
        sp_layout.addWidget(self.slider_sp)

        ticks_layout = QtWidgets.QHBoxLayout()
        for txt in ("-100 RPM", "0", "+100 RPM"):
            lbl_t = QtWidgets.QLabel(txt)
            lbl_t.setObjectName("SubLabel")
            if txt == "0":
                lbl_t.setAlignment(QtCore.Qt.AlignCenter)
            elif txt == "+100 RPM":
                lbl_t.setAlignment(QtCore.Qt.AlignRight)
            ticks_layout.addWidget(lbl_t)
        sp_layout.addLayout(ticks_layout)

        self.btn_stop = QtWidgets.QPushButton("DETENER MOTOR (STOP)")
        self.btn_stop.setObjectName("BtnStop")
        self.btn_stop.clicked.connect(self.stop_motor)
        sp_layout.addWidget(self.btn_stop)

        sidebar_layout.addWidget(card_sp)

        # --- Tarjeta 3: Ganancias Kp y Ki ---
        card_pid = QtWidgets.QFrame()
        card_pid.setObjectName("Card")
        pid_layout = QtWidgets.QVBoxLayout(card_pid)
        pid_layout.setContentsMargins(14, 14, 14, 14)
        pid_layout.setSpacing(10)

        lbl_pid_title = QtWidgets.QLabel("SINTONIZACIÓN PI")
        lbl_pid_title.setObjectName("SectionTitle")
        pid_layout.addWidget(lbl_pid_title)

        grid_pid = QtWidgets.QGridLayout()
        grid_pid.setVerticalSpacing(10)
        grid_pid.setHorizontalSpacing(10)

        lbl_kp = QtWidgets.QLabel("Kp")
        lbl_kp.setFont(QtGui.QFont("Segoe UI", 11, QtGui.QFont.Bold))
        lbl_kp_sub = QtWidgets.QLabel("Proporcional")
        lbl_kp_sub.setObjectName("SubLabel")
        kp_text_box = QtWidgets.QVBoxLayout()
        kp_text_box.setSpacing(0)
        kp_text_box.addWidget(lbl_kp)
        kp_text_box.addWidget(lbl_kp_sub)

        self.spin_kp = QtWidgets.QDoubleSpinBox()
        self.spin_kp.setRange(0.0, 500.0)
        self.spin_kp.setDecimals(2)
        self.spin_kp.setSingleStep(0.5)
        self.spin_kp.setValue(10.0)
        self.spin_kp.valueChanged.connect(self.send_parameters)

        lbl_ki = QtWidgets.QLabel("Ki")
        lbl_ki.setFont(QtGui.QFont("Segoe UI", 11, QtGui.QFont.Bold))
        lbl_ki_sub = QtWidgets.QLabel("Integral")
        lbl_ki_sub.setObjectName("SubLabel")
        ki_text_box = QtWidgets.QVBoxLayout()
        ki_text_box.setSpacing(0)
        ki_text_box.addWidget(lbl_ki)
        ki_text_box.addWidget(lbl_ki_sub)

        self.spin_ki = QtWidgets.QDoubleSpinBox()
        self.spin_ki.setRange(0.0, 500.0)
        self.spin_ki.setDecimals(2)
        self.spin_ki.setSingleStep(0.5)
        self.spin_ki.setValue(5.0)
        self.spin_ki.valueChanged.connect(self.send_parameters)

        grid_pid.addLayout(kp_text_box, 0, 0)
        grid_pid.addWidget(self.spin_kp, 0, 1)
        grid_pid.addLayout(ki_text_box, 1, 0)
        grid_pid.addWidget(self.spin_ki, 1, 1)
        grid_pid.setColumnStretch(1, 1)

        pid_layout.addLayout(grid_pid)
        sidebar_layout.addWidget(card_pid)
        sidebar_layout.addStretch()

        root_layout.addWidget(sidebar)

        # =========================================================
        # COLUMNA DERECHA: Tarjetas KPI + Gráfica en Tiempo Real
        # =========================================================
        main_area = QtWidgets.QWidget()
        area_layout = QtWidgets.QVBoxLayout(main_area)
        area_layout.setContentsMargins(0, 0, 0, 0)
        area_layout.setSpacing(12)

        # --- Fila superior de 3 KPIs ---
        kpi_row = QtWidgets.QHBoxLayout()
        kpi_row.setSpacing(12)

        # KPI 1: RPM Real
        card_kpi_rpm = QtWidgets.QFrame()
        card_kpi_rpm.setObjectName("Card")
        l1 = QtWidgets.QVBoxLayout(card_kpi_rpm)
        l1.setContentsMargins(16, 12, 16, 12)
        t1 = QtWidgets.QLabel("VELOCIDAD MEDIDA")
        t1.setObjectName("SectionTitle")
        self.lbl_rpm = QtWidgets.QLabel("0.0 RPM")
        self.lbl_rpm.setFont(QtGui.QFont("Segoe UI", 18, QtGui.QFont.Bold))
        self.lbl_rpm.setStyleSheet("color: #0D9488;")
        l1.addWidget(t1)
        l1.addWidget(self.lbl_rpm)
        kpi_row.addWidget(card_kpi_rpm, stretch=1)

        # KPI 2: Setpoint Actual
        card_kpi_sp = QtWidgets.QFrame()
        card_kpi_sp.setObjectName("Card")
        l2 = QtWidgets.QVBoxLayout(card_kpi_sp)
        l2.setContentsMargins(16, 12, 16, 12)
        t2 = QtWidgets.QLabel("SETPOINT ACTUAL")
        t2.setObjectName("SectionTitle")
        self.lbl_kpi_sp = QtWidgets.QLabel("0.0 RPM")
        self.lbl_kpi_sp.setFont(QtGui.QFont("Segoe UI", 18, QtGui.QFont.Bold))
        self.lbl_kpi_sp.setStyleSheet("color: #4F46E5;")
        l2.addWidget(t2)
        l2.addWidget(self.lbl_kpi_sp)
        kpi_row.addWidget(card_kpi_sp, stretch=1)

        # KPI 3: Estado / Sentido de Giro
        card_kpi_state = QtWidgets.QFrame()
        card_kpi_state.setObjectName("Card")
        l3 = QtWidgets.QVBoxLayout(card_kpi_state)
        l3.setContentsMargins(16, 12, 16, 12)
        t3 = QtWidgets.QLabel("SENTIDO / ESTADO")
        t3.setObjectName("SectionTitle")
        self.lbl_state = QtWidgets.QLabel("Detenido")
        self.lbl_state.setFont(QtGui.QFont("Segoe UI", 16, QtGui.QFont.Bold))
        self.lbl_state.setStyleSheet("color: #64748B;")
        l3.addWidget(t3)
        l3.addWidget(self.lbl_state)
        kpi_row.addWidget(card_kpi_state, stretch=1)

        area_layout.addLayout(kpi_row)

        # --- Tarjeta de Gráfica PyQtGraph en Modo Claro ---
        card_graph = QtWidgets.QFrame()
        card_graph.setObjectName("Card")
        graph_layout = QtWidgets.QVBoxLayout(card_graph)
        graph_layout.setContentsMargins(14, 14, 14, 14)

        graph_header = QtWidgets.QHBoxLayout()
        lbl_graph_title = QtWidgets.QLabel("SUPERVISIÓN EN TIEMPO REAL")
        lbl_graph_title.setObjectName("SectionTitle")
        graph_header.addWidget(lbl_graph_title)
        graph_header.addStretch()
        lbl_graph_sub = QtWidgets.QLabel("Referencia vs. RPM medidas (ventana de 200 muestras)")
        lbl_graph_sub.setObjectName("SubLabel")
        graph_header.addWidget(lbl_graph_sub)
        graph_layout.addLayout(graph_header)

        pg.setConfigOptions(antialias=True)
        self.graph_widget = pg.PlotWidget()
        self.graph_widget.setBackground("#FFFFFF")
        self.graph_widget.showGrid(x=True, y=True, alpha=0.18)
        self.graph_widget.setLabel("left", "Velocidad (RPM)", color="#475569")
        self.graph_widget.setLabel("bottom", "Muestras (50 ms)", color="#475569")

        for axis_name in ("left", "bottom"):
            ax = self.graph_widget.getAxis(axis_name)
            ax.setPen(pg.mkPen("#CBD5E1"))
            ax.setTextPen("#475569")

        legend = self.graph_widget.addLegend(offset=(12, 12), labelTextColor="#0F172A")
        legend.setBrush(pg.mkBrush(248, 250, 252, 230))
        legend.setPen(pg.mkPen("#CBD5E1"))

        zero_line = pg.InfiniteLine(
            pos=0, angle=0,
            pen=pg.mkPen("#94A3B8", width=1, style=QtCore.Qt.DotLine)
        )
        self.graph_widget.addItem(zero_line)

        self.curve_setpoint = self.graph_widget.plot(
            self.setpoint_data,
            pen=pg.mkPen(color="#4F46E5", width=2.2, style=QtCore.Qt.DashLine),
            name="Setpoint (RPM)"
        )
        self.curve_rpm = self.graph_widget.plot(
            self.rpm_data,
            pen=pg.mkPen(color="#0D9488", width=2.5),
            name="RPM Real"
        )

        graph_layout.addWidget(self.graph_widget, stretch=1)
        area_layout.addWidget(card_graph, stretch=1)

        root_layout.addWidget(main_area, stretch=1)

        self.refresh_ports()

        self.timer = QtCore.QTimer()
        self.timer.setInterval(20)
        self.timer.timeout.connect(self.read_serial)

    def refresh_ports(self):
        self.port_combo.clear()
        for p in serial.tools.list_ports.comports():
            self.port_combo.addItem(f"{p.device} - {p.description}", p.device)

    def toggle_connection(self):
        if self.ser is None or not self.ser.is_open:
            port = self.port_combo.currentData()
            if not port:
                QtWidgets.QMessageBox.warning(self, "Aviso", "No hay puertos COM disponibles.")
                return
            try:
                self.ser = serial.Serial(port, 115200, timeout=0.05)
                self.ser.reset_input_buffer()
                self.btn_connect.setText("Desconectar")
                self.btn_connect.setStyleSheet(
                    "background-color: #334155; color: #FFFFFF; border: none;"
                )
                self.lbl_conn_badge.setText("Conectado")
                self.lbl_conn_badge.setStyleSheet(
                    "background-color: #DCFCE7; color: #166534; padding: 3px 9px; "
                    "border-radius: 10px; font-size: 11px; font-weight: 700;"
                )
                self.timer.start()
                self.send_parameters()
            except Exception as e:
                QtWidgets.QMessageBox.critical(self, "Error", f"No se pudo abrir {port}:\n{e}")
        else:
            self.timer.stop()
            self.ser.close()
            self.btn_connect.setText("Conectar")
            self.btn_connect.setStyleSheet("")
            self.lbl_conn_badge.setText("Desconectado")
            self.lbl_conn_badge.setStyleSheet(
                "background-color: #FEE2E2; color: #991B1B; padding: 3px 9px; "
                "border-radius: 10px; font-size: 11px; font-weight: 700;"
            )
            self.lbl_state.setText("Desconectado")
            self.lbl_state.setStyleSheet("color: #64748B;")

    def on_slider_changed(self, value):
        self.lbl_sp_val.setText(f"{value} RPM")
        self.lbl_kpi_sp.setText(f"{float(value):.1f} RPM")
        self.send_parameters()

    def stop_motor(self):
        self.slider_sp.setValue(0)
        self.send_parameters()

    def send_parameters(self):
        sp = float(self.slider_sp.value())
        kp = float(self.spin_kp.value())
        ki = float(self.spin_ki.value())

        if self.ser and self.ser.is_open:
            try:
                payload = f"S:{sp:.1f},P:{kp:.2f},I:{ki:.2f}\n"
                self.ser.write(payload.encode("utf-8"))
                self.ser.flush()
            except Exception as e:
                print(f"Error TX: {e}")

    def read_serial(self):
        if not (self.ser and self.ser.is_open):
            return

        while self.ser.in_waiting:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue

                parts = line.split(",")
                if len(parts) == 2:
                    sp = float(parts[0].strip())
                    rpm = float(parts[1].strip())

                    self.lbl_rpm.setText(f"{rpm:.1f} RPM")
                    self.lbl_kpi_sp.setText(f"{sp:.1f} RPM")

                    if rpm > 0.5:
                        self.lbl_state.setText("Horario ↻")
                        self.lbl_state.setStyleSheet("color: #059669;")
                    elif rpm < -0.5:
                        self.lbl_state.setText("Antihorario ↺")
                        self.lbl_state.setStyleSheet("color: #E11D48;")
                    else:
                        self.lbl_state.setText("Detenido")
                        self.lbl_state.setStyleSheet("color: #64748B;")

                    self.setpoint_data.pop(0)
                    self.setpoint_data.append(sp)
                    self.rpm_data.pop(0)
                    self.rpm_data.append(rpm)

                    self.curve_setpoint.setData(self.setpoint_data)
                    self.curve_rpm.setData(self.rpm_data)
            except ValueError:
                pass
            except Exception as e:
                print(f"Error RX: {e}")
                break

    def closeEvent(self, event):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(b"S:0.0,P:10.0,I:5.0\n")
                self.ser.close()
            except Exception:
                pass
        event.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    window = DashboardPIDMonitor()
    window.show()
    sys.exit(app.exec_())