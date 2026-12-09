import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QObject, pyqtSignal
from PyQt5.QtWidgets import QApplication

from anyplug_ui.backend import Workcell
from anyplug_ui.pages import Settings


class ManagedStub(QObject):
    changed = pyqtSignal()
    inventory_changed = pyqtSignal()
    manager_reply = pyqtSignal(str, str, bool, str)
    managed = True
    interactive = False
    mode = "MANAGED"
    state = "Idle"
    owner = "—"
    profile = Workcell("test", ())
    manager_busy = False
    request = None

    def manager_connected(self):
        return True

    def request_manager(self, role, operation, configuration):
        self.request = role, operation, configuration
        return True


def test_import_uses_visible_path_without_modal_dialog(tmp_path):
    app = QApplication.instance() or QApplication([])
    backend = ManagedStub()
    page = Settings(backend)
    page.show()
    path = tmp_path / "machine.yaml"
    path.write_text("cameras: []\n")
    page.machine_path.setText(str(path))
    page.open.click()
    assert backend.request == ("", "import", "cameras: []\n")
    assert "Importing" in page.import_notice.text()
    backend.manager_reply.emit("", "import", True, "Saved 9 devices")
    assert "Saved 9 devices" in page.import_notice.text()
    page.machine_path.setText(str(path.with_name("missing.yaml")))
    page.open.click()
    assert "Import failed" in page.import_notice.text()
    page.close()
    app.processEvents()
