fn matches(pattern: &[u8], value: &[u8]) -> bool {
    match (pattern, value) {
        ([], []) => true,
        ([b'?', pattern @ ..], [_, value @ ..]) => matches(pattern, value),
        ([b'[', first, b'-', last, b']', pattern @ ..], [character, value @ ..]) => {
            (first..=last).contains(&character) && matches(pattern, value)
        }
        ([expected, pattern @ ..], [character, value @ ..]) => {
            expected == character && matches(pattern, value)
        }
        _ => false,
    }
}

#[test]
fn udev_rules_cover_all_usb_devices() {
    let rules: Vec<(&str, &str)> = neuromorphic_drivers::UDEV_RULES
        .lines()
        .map(|line| {
            let attribute = |name| line.split(name).nth(1).unwrap().split('"').nth(1).unwrap();
            (
                attribute("ATTRS{idVendor}=="),
                attribute("ATTRS{idProduct}=="),
            )
        })
        .collect();
    for (vendor_id, product_id, name) in neuromorphic_drivers::devices::usb_vendor_and_product_ids()
    {
        assert!(
            rules.iter().any(|(vendor_pattern, product_pattern)| {
                matches(
                    vendor_pattern.as_bytes(),
                    format!("{vendor_id:04x}").as_bytes(),
                ) && matches(
                    product_pattern.as_bytes(),
                    format!("{product_id:04x}").as_bytes(),
                )
            }),
            "no udev rule matches {name} ({vendor_id:04x}:{product_id:04x})"
        );
    }
}
