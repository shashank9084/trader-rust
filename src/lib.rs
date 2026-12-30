
use godot::prelude::*;


struct TraderRust;

#[gdextension]
unsafe impl ExtensionLibrary for TraderRust {}


#[derive(GodotClass)]
#[class(init, base=RefCounted)]
pub struct RustMaths;

#[godot_api]
impl RustMaths {
    #[func]
    pub fn get_prime_count(num: i64) -> i64 {
        let mut total: i64 = 0;

        for n in 2..num {
            let mut is_prime = true;
            let limit = (n as f64).sqrt() as i64;

            for j in 2..=limit {
                if n % j == 0 {
                    is_prime = false;
                    break;
                }
            }

            if is_prime {
                total += n;
            }
        }

        total
    }
}
