use godot::prelude::*;

struct TraderExtension;

#[gdextension]
unsafe impl ExtensionLibrary for TraderExtension {}

#[derive(GodotClass)]
#[class(base=Node)]
struct Market {
    base: Base<Node>,
}

#[godot_api]
impl INode for Market {
    fn init(base: Base<Node>) -> Self {
        Self { base }
    }
}
