# frozen_string_literal: true

require "fileutils"
require "json"

# Sharing a run's examples between parallel workers (`rake spec` starts them: the same rspec in
# every process, with SPEC_QUEUE naming a directory they share). Every worker loads every spec
# and walks the examples in the same order; an example runs in the first worker to get to it and
# the others pass it over. So the workers stay busy until the run is over, however uneven the
# spec files are (parallel_rspec hands out whole files, and the slowest pile decides how long the
# run takes), and a worker that dies only loses the example it was running. The slowest
# examples of the last run (tmp/spec-runtimes.json) go first, so the run doesn't end with one
# worker on a long example it started late.
#
# Examples are independent (each boots its own simulator, and a group's fixtures are built by
# whichever worker needs them, from the setup cache), so any worker can run any of them.
#
# SHARD=1/2 (2/2) keeps every second example: the run's share on one of two machines, as CI
# splits the OG's. Without SPEC_QUEUE (a plain rspec, parallel_rspec) nothing here applies.
module WorkQueue
  DIR = ENV.fetch("SPEC_QUEUE", "")
  SHARD = ENV.fetch("SHARD", "")
  # How long each example took when it last ran in a queue, by its full description.
  RUNTIMES = File.join(Builds::HERE, "tmp/spec-runtimes.json")

  # Passes over an example another worker took (or another shard's): not run, not reported.
  module Claimed
    def run(example_group_instance, reporter)
      WorkQueue.take(self) ? super : true
    end
  end

  # Reports the whole run's totals once every worker is done (each prints its own summary and
  # failures; parallel_test runs them without knowing they are tests), and records how long the
  # examples took.
  class Tally
    def initialize
      @runtimes = {}
    end

    def example_finished(notification)
      example = notification.example
      @runtimes[example.full_description] = example.execution_result.run_time.to_f.round(2)
    end

    def dump_summary(summary)
      counts = { examples: summary.example_count, failures: summary.failure_count,
                 pending: summary.pending_count, errors: summary.errors_outside_of_examples_count }
      File.write(File.join(DIR, "tally-#{Process.pid}.json"), JSON.generate(counts:, runtimes: @runtimes))
      return unless ParallelTests.first_process?

      tallies = Dir[File.join(DIR, "tally-*.json")].map { JSON.parse(File.read(_1)) }
      File.write(RUNTIMES, JSON.generate(tallies.reduce(WorkQueue.runtimes) { |all, t| all.merge(t["runtimes"]) }))
      total = tallies.each_with_object(Hash.new(0)) { |t, sum| t["counts"].each { |k, n| sum[k] += n } }
      left = WorkQueue.examples.size - Dir.children(File.join(DIR, "taken")).size
      line = "#{tallies.size} workers: #{total['examples']} examples, #{total['failures']} failures"
      line += ", #{total['pending']} pending" if total["pending"].positive?
      line += ", #{total['errors']} errors outside of examples" if total["errors"].positive?
      line += ", #{left} not run" if left.positive?
      RSpec.configuration.output_stream.puts "\n#{line}"
    end
  end

  module_function

  def enabled? = !DIR.empty?

  # [this machine's shard, how many there are], the shard from 0.
  def shard
    @shard ||= if SHARD.empty?
                 [0, 1]
               else
                 index, count = SHARD.split("/").map { Integer(_1) }
                 raise ArgumentError, "SHARD=#{SHARD}: i/n with 1 <= i <= n" unless count && index.between?(1, count)

                 [index - 1, count]
               end
  end

  # This shard's examples (those the run's filters leave), by id, in the order they are defined:
  # where each is in the whole run's.
  def examples
    @examples ||= begin
      all = RSpec.world.all_example_groups.flat_map { RSpec.world.filtered_examples[_1] }
      index, count = shard
      all.each_with_index.select { |_, i| i % count == index }.to_h.transform_keys(&:id)
    end
  end

  # Whether this worker runs `example`: it is in this shard and no worker took it before.
  def take(example)
    return true unless enabled?

    index = examples[example.id] or return false
    File.open(File.join(DIR, "taken", index.to_s), File::CREAT | File::EXCL | File::WRONLY).close
    true
  rescue Errno::EEXIST
    false
  end

  # The examples' recorded run times ({} before the first run).
  def runtimes
    @runtimes ||= File.exist?(RUNTIMES) ? JSON.parse(File.read(RUNTIMES)) : {}
  rescue JSON::ParserError
    @runtimes = {}
  end

  # How early an example, or a group for its slowest one, goes: its recorded run time; one
  # never run before goes first.
  def weight(item)
    return runtimes.fetch(item.full_description, Float::INFINITY) if item.is_a?(RSpec::Core::Example)

    (@weights ||= {})[item] ||=
      item.descendants.flat_map { RSpec.world.filtered_examples[_1] }.map { weight(_1) }.max || 0
  end

  # Call after the configuration's own ordering is set: this one replaces it.
  def install(config)
    return unless enabled?

    FileUtils.mkdir_p(File.join(DIR, "taken"))
    RSpec::Core::Example.prepend(Claimed)
    config.reporter.register_listener(Tally.new, :example_finished, :dump_summary)
    return if runtimes.empty?

    config.register_ordering(:global) { |items| items.sort_by.with_index { |item, i| [-weight(item), i] } }
  end
end
