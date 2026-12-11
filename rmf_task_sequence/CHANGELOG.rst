^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmf_task_sequence
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.12.1 (2026-12-11)
-------------------
* Return the header in GoToPlace when no destination is reachable (`#159 <https://github.com/open-rmf/rmf_task/issues/159>`_)
* Merge pull request `#153 <https://github.com/open-rmf/rmf_task/issues/153>`_ from HappySamuel/fix/150-cancel-while-interrupted
  Fix cancelling or killing a task while it is interrupted
* Contributors: HappySamuel, Mosiwon

2.12.0 (2026-11-13)
-------------------
* Fix Task::Active::rewind() so it actually rewinds (`#154 <https://github.com/open-rmf/rmf_task/issues/154>`_)
  Assisted-by: Claude Opus 5.5 <noreply@anthropic.com>
* Add GoToZone task-sequence event (`#136 <https://github.com/open-rmf/rmf_task/issues/136>`_)
  Co-authored-by: kjchee <keai_jiang_chee@cgh.com.sg>
  Co-authored-by: Loke Ji Xian <loke_ji_xian@cgh.com.sg>
* bump cmake version (`#151 <https://github.com/open-rmf/rmf_task/issues/151>`_)
* Contributors: Aaron Chong, HappySamuel, chart

2.11.0 (2026-09-26)
-------------------
* Add explicit rmf_traffic dependencies (`#145 <https://github.com/open-rmf/rmf_task/issues/145>`_)
* Contributors: Plumezz

2.9.0 (2026-01-13)
------------------
* Fix nullopt dereference in GoToPlace goal selection (`#130 <https://github.com/open-rmf/rmf_task/issues/130>`_)
* Introduce start_at_departure option for go_to_place event (`#128 <https://github.com/open-rmf/rmf_task/issues/128>`_)
* Contributors: kj

2.10.0 (2026-06-15)
-------------------
* Fix poorly defined nlohmann_json conversion (`#137 <https://github.com/open-rmf/rmf_task/issues/137>`_)
* Resolve warnings (`#135 <https://github.com/open-rmf/rmf_task/issues/135>`_)
  * resolve warnings
  * resolve UB
  ---------
* Prepare for release 2.9 (`#131 <https://github.com/open-rmf/rmf_task/issues/131>`_)
  * Update changelogs
  * Remove out of date version numbers
  * 2.9.0
  * Put version numbers back in
  ---------
* Fix nullopt dereference in GoToPlace goal selection (`#130 <https://github.com/open-rmf/rmf_task/issues/130>`_)
* Introduce start_at_departure option for go_to_place event (`#128 <https://github.com/open-rmf/rmf_task/issues/128>`_)
* Contributors: Aaron Chong, Grey, kj

2.8.0 (2025-06-09)
------------------

2.7.0 (2024-11-27)
------------------

2.6.0 (2024-06-12)
------------------

2.5.0 (2024-06-01)
------------------
* Reformat with uncrustify available in noble (`#119 <https://github.com/open-rmf/rmf_task/pull/119>`_)
* Protect phase switch from race conditions (`#111 <https://github.com/open-rmf/rmf_task/pull/111>`_)
* Cancellation phase (`#107 <https://github.com/open-rmf/rmf_task/pull/107>`_)
* Do not segfault when models cannot be generated (`#109 <https://github.com/open-rmf/rmf_task/pull/109>`_)
* Return nullptr is goal set is empty (`#108 <https://github.com/open-rmf/rmf_task/pull/108>`_)
* Contributors: Grey, Yadunund

2.4.0 (2023-12-22)
------------------
* Add support for multiple destinations to choose from. (`#101 <https://github.com/open-rmf/rmf_task/pull/101>`_)
* Contributors: Arjo Chakravartyi, Grey

2.3.3 (2023-12-15)
------------------
* Fix edge case for task sequences (`#102 <https://github.com/open-rmf/rmf_task/pull/102>`_)

2.3.2 (2023-08-10)
------------------
* Fix battery drain crash for GoToPlace (`#94 <https://github.com/open-rmf/rmf_task/pull/94>`_)
* Contributors: Yadunund

2.3.1 (2023-06-30)
------------------
* Added ``rmf_task_sequence`` to workflows and fixed codestyle (`#91 <https://github.com/open-rmf/rmf_task/pull/91>`_)
* Added ``requester`` and ``request_time`` fields to ``rmf_task::Task::Booking`` (`#81 <https://github.com/open-rmf/rmf_task/pull/81>`_)
* Contributors: Aaron Chong

2.3.0 (2023-06-08)
------------------

2.2.0 (2023-06-06)
------------------
* Switch to rst changelogs
* Contributors: Yadunund

2.1.3 (2022-04-17)
------------------
* Fix battery consumption modeling for perform_action tasks (`#76 <https://github.com/open-rmf/rmf_task/pull/76>`_)
* Add missing buildtool_depend on cmake (`#75 <https://github.com/open-rmf/rmf_task/pull/75>`_)
* Contributors: Luca Della Vedova, Scott K Logan, Yadunund

2.1.2 (2022-11-14)
------------------

2.1.1 (2022-10-11)
------------------
* Add find_package/find_dependency for vendored project.
  The vendor package for nlohmann_json_schema_validator was previously
  exporting dependency info for that package, however that is not the
  recommended workflow for vendor packages which are ideally as
  transparent as possible.
* Allow GoToPlace to know about expected future destinations (`#61 <https://github.com/open-rmf/rmf_task/pull/61>`_)
* Contributors: Grey, Marco A. Gutiérrez, Steven! Ragnarök

2.1.0 (2022-05-19)
------------------
*  Allow GoToPlace to know about expected future destinations (`#61 <https://github.com/open-rmf/rmf_task/pull/61>`_)

2.0.0 (2022-02-14)
------------------
* Support flexible task definitions (`#39 <https://github.com/open-rmf/rmf_task/pull/39>`_)
  * Provide an implementation for phase-sequence based tasks
  * Arbitrary phases can be implemented downstream
  * A simple event-wrapping phase implementation is provided
  * Events can be composed into a tree-structure of sequential events
  * Downstream users can implement arbitrary events
