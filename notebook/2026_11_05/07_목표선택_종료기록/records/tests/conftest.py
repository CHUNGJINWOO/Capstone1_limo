import itertools
import pytest


@pytest.fixture(autouse=True)
def unique_session_prefix(tmp_path, monkeypatch):
    from test_session import Handle
    original = Handle.__init__
    counter = itertools.count()
    def initialize(self, *args, **kwargs):
        original(self, *args, **kwargs)
        self.request.output_prefix = str(tmp_path / ('session'+str(next(counter))))
    monkeypatch.setattr(Handle, '__init__', initialize)
