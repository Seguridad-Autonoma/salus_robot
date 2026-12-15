#!/usr/bin/env python3
"""Produce a temporary copy of the local offline harness with Nav2 inflation.

This modifies only the external SALUS reproduction harness supplied by the
operator; it never edits Nav2 sources or writes recorded data to the repo.
"""
import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    source = args.source.read_text()
    old = 'rclcpp::Parameter("plugins",std::vector<std::string>{})'
    target = '  if(costmap->on_configure(rclcpp_lifecycle::State())'
    if source.count(old) != 1 or source.count(target) != 1:
        raise ValueError('unexpected reproduction harness; refusing to rewrite')
    source = source.replace(old, 'rclcpp::Parameter("plugins",std::vector<std::string>{"inflation_layer"})')
    source = source.replace(target, '''  costmap->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
  costmap->set_parameter(rclcpp::Parameter("resolution",
    fixture.at("cases").at(0).at("map").at("resolution").get<double>()));
  costmap->declare_parameter("inflation_layer.inflation_radius", 1.5);
  costmap->declare_parameter("inflation_layer.cost_scaling_factor", 1.4);
''' + target)
    with args.destination.open('x') as stream:
        stream.write(source)


if __name__ == '__main__':
    main()
