from fastapi import FastAPI

class AddCheckpointRequest(BaseModel):
    name: str
    position_x: float
    position_y: float
    position_z: float = 0.0
    orientation_x: float = 0.0
    orientation_y: float = 0.0
    orientation_z: float = 0.0
    orientation_w: float

def create_app(core):
    app = FastAPI(title="Go2 Commander HTTP API")

    @app.post("/start_next")
    def start_next():
        ok, msg = core.start_next()
        return {"success": ok, "message": msg}

    @app.post("/cancel")
    def cancel():
        ok, msg = core.cancel()
        return {"success": ok, "message": msg}

    @app.post("/reset")
    def reset_counter():
        ok, msg = core.reset_counter()
        return {"success": ok, "message": msg}
    
    @app.post("/add_checkpoint")
    def add_checkpoint(req: AddCheckpointRequest):
        payload = req.dict()
        name = payload.pop("name")
        ok, msg = core.add_checkpoint(name, payload)
        return {"success": ok, "message": msg}

    @app.get("/status")
    def status():
        return core.status()

    return app
